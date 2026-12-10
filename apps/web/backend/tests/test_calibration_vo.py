from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import pytest

from atd_api import calibration_vo, offline
from atd_api.store import Store, read_json


@pytest.mark.parametrize('outcome', ['success', 'unsupported', 'missing_pose', 'changed_bag'])
def test_calibration_vo_publication(tmp_path, outcome):
    store = Store(tmp_path / 'record', tmp_path / 'results')
    bag = store.record_root / 'day1/lap'
    bag.mkdir(parents=True)
    metadata = bag / 'metadata.yaml'
    metadata.write_bytes(b'recording metadata')
    digest = sha256(metadata.read_bytes()).hexdigest()
    pose_bytes = b'1.0 0 0 0 0 0 0 1\n'
    messages = []
    timings = []

    def run(argv, *, allowed_exit_codes, env):
        assert argv[:4] == ['ros2', 'run', 'atd_vehicle_calibration', 'generate_vo']
        options = dict(zip(argv[4::2], argv[5::2]))
        assert options['--bag'] == str(bag)
        assert options['--base-frame'] == 'base_link' and options['--slam-max-map-size'] == '0'
        assert read_json(options['--camera-config']) == offline.stereo_topics(offline.DEFAULT_INPUTS)
        assert env['ROS_DOMAIN_ID'] == '93' and allowed_exit_codes == (0, 4)
        if outcome == 'unsupported':
            return 4
        if outcome != 'missing_pose':
            pose = Path(options['--output']) / offline.ODOM_POSES.relative_to('nvidia')
            pose.parent.mkdir()
            pose.write_bytes(pose_bytes)
        if outcome == 'changed_bag':
            metadata.write_bytes(b'changed')
        return 0

    task = SimpleNamespace(run=run, check=lambda: None, log=messages.append,
                           record_timing=lambda label, seconds: timings.append((label, seconds)))
    root = store.result_root / calibration_vo.POSE_RUNS
    if outcome in ('missing_pose', 'changed_bag'):
        with pytest.raises(ValueError, match='odom_poses|metadata'):
            calibration_vo.build(store, task, 'first', 'day1/lap', digest)
    else:
        assert calibration_vo.build(store, task, 'first', 'day1/lap', digest) is (outcome == 'success')
    assert not list(store.maps_root.iterdir())
    assert not list(root.glob('.vo-*'))
    assert len(timings) == 1 and timings[0][0] == '校正用 VO の生成' and timings[0][1] >= 0
    target = root / 'first'
    if outcome != 'success':
        assert not target.exists()
        return
    assert (target / offline.ODOM_POSES).read_bytes() == pose_bytes
    source = read_json(target / 'mapping.json')['source']
    assert source['kind'] == 'nvidia_calibration_vo' and source['metadata_sha256'] == digest
    assert source['mapping_options']['ground_constraint'] is True
    assert source['odom_poses'] == dict(path=offline.ODOM_POSES.as_posix(), frame='base_link',
                                        sha256=sha256(pose_bytes).hexdigest())
    with pytest.raises(ValueError, match='同名'):
        calibration_vo.build(store, task, 'first', 'day1/lap', digest)
