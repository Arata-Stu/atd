from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import pytest

from atd_api import calibration_vo, offline
from atd_api.store import Store, atomic_json, read_json


@pytest.mark.parametrize('outcome', ['success', 'unsupported', 'missing_options', 'invalid_options', 'missing_pose', 'changed_bag'])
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

    def run(argv, *, env):
        assert argv[:5] == ['ros2', 'run', 'atd_vehicle_calibration', 'generate_vo', '--vo-only']
        options = dict(zip(argv[5::2], argv[6::2]))
        assert options['--bag'] == str(bag)
        assert options['--base-frame'] == 'base_link' and '--slam-max-map-size' not in argv
        assert read_json(options['--camera-config']) == offline.stereo_topics(offline.DEFAULT_INPUTS)
        assert env['ROS_DOMAIN_ID'] == '93'
        if outcome == 'unsupported':
            raise ValueError('終了コード 4')
        output = Path(options['--output'])
        if outcome != 'missing_options':
            atomic_json(output / 'odometry_options.json', dict(ground_constraint=True, slam=(outcome == 'invalid_options')))
        if outcome != 'missing_pose':
            pose = output / offline.ODOM_POSES.relative_to('nvidia')
            pose.parent.mkdir()
            pose.write_bytes(pose_bytes)
        if outcome == 'changed_bag':
            metadata.write_bytes(b'changed')
        return 0

    task = SimpleNamespace(run=run, check=lambda: None, log=messages.append,
                           record_timing=lambda label, seconds: timings.append((label, seconds)))
    root = store.result_root / calibration_vo.POSE_RUNS
    if outcome != 'success':
        with pytest.raises(ValueError, match='odom_poses|metadata|終了コード 4|SLAM 無効'):
            calibration_vo.build(store, task, 'first', 'day1/lap', digest)
    else:
        calibration_vo.build(store, task, 'first', 'day1/lap', digest)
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
    assert source['odometry_options'] == {'ground_constraint': True, 'slam': False}
    assert 'mapping_options' not in source
    assert read_json(target / 'nvidia/odometry_options.json') == source['odometry_options']
    assert source['odom_poses'] == dict(path=offline.ODOM_POSES.as_posix(), frame='base_link',
                                        sha256=sha256(pose_bytes).hexdigest())
    with pytest.raises(ValueError, match='同名'):
        calibration_vo.build(store, task, 'first', 'day1/lap', digest)


@pytest.mark.parametrize('options', [None, {}, {'ground_constraint': 1, 'slam': 0},
    {'ground_constraint': True, 'slam': False, 'legacy': True}])
def test_odometry_options_require_exact_booleans(options):
    assert not calibration_vo.is_ground_vo(options)
