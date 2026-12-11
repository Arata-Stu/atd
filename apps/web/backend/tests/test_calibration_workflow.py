"""Notebook の校正ジョブ。ROS/GPU 実行だけを置き換え、保存境界と再利用を検査する。"""
from hashlib import sha256
from pathlib import Path
from unittest.mock import Mock, patch

import pytest

from atd_api import calibration
from atd_api.jobs import Cancelled, Jobs, Task
from atd_api.store import Store, atomic_json, read_json
from atd_api.worker import execute


def write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(content)


@pytest.fixture
def store(tmp_path):
    store = Store(tmp_path / 'bags', tmp_path / 'results')
    for name in ['a/run', 'b/run']:
        write(store.record_root / name / 'metadata.yaml', name.encode())
    return store


def make_pose(store, key, bag, digest=None, *, frame='base_link', archive=True, legacy=False):
    folder = (store.result_root / calibration.calibration_vo.POSE_RUNS if archive else store.maps_root) / key
    metadata = (store.record_root / bag / 'metadata.yaml').read_bytes()
    kind = 'nvidia_calibration_vo' if archive else 'nvidia_offline'
    source = dict(kind=kind, bag=bag, metadata_sha256=digest or sha256(metadata).hexdigest(), inputs=dict(base_frame='base_link'))
    if archive and not legacy:
        source['odometry_options'] = {'ground_constraint': True, 'slam': False}
    else:
        source['mapping_options'] = {'ground_constraint': True, 'slam_max_map_size': 0}
    poses = b'0 0 0 0 0 0 0 1\n'
    if frame is not None:
        source['odom_poses'] = dict(path=calibration.POSE_FILE.as_posix(), sha256=sha256(poses).hexdigest(), frame=frame)
    atomic_json(folder / 'mapping.json', dict(source=source))
    write(folder / calibration.POSE_FILE, poses)
    return folder


def request(store, **args):
    return calibration.payload(store, dict(bag='a/run') | args)


def task_with_result(eligible=3):
    task = Mock(key='example', state={})

    def run(argv, **kwargs):
        if '--output' not in argv:
            return 0
        output = Path(argv[argv.index('--output') + 1])
        bag = Path(argv[argv.index('--bag') + 1])
        write(output / 'response.png', b'png')
        write(output / 'timeseries.csv', b'time,velocity')
        atomic_json(output / 'summary.json', dict(schema_version=1,
            analysis=dict(coverage=dict(exclusion_reasons={'pico_gap': 4 - eligible})), source=dict(
            bag=str(bag), poses=argv[argv.index('--poses') + 1], pose_frame=argv[argv.index('--pose-frame') + 1],
            poses_sha256=sha256(Path(argv[argv.index('--poses') + 1]).read_bytes()).hexdigest(),
            metadata_sha256=sha256((bag / 'metadata.yaml').read_bytes()).hexdigest()),
            eligible_samples=eligible, timeseries_samples=4))
        return 0 if eligible else 2
    task.run.side_effect = run
    return task


def test_discover_and_revalidate_generation_source(store):
    valid = make_pose(store, 'valid', 'a/run')
    make_pose(store, 'other', 'b/run', sha256(b'a/run').hexdigest())
    make_pose(store, 'outdated', 'a/run', sha256(b'old').hexdigest())
    empty = make_pose(store, 'empty', 'a/run', frame=None)
    write(empty / calibration.POSE_FILE, b'')
    symlink = make_pose(store, 'symlink', 'a/run', frame=None)
    linked = symlink / calibration.POSE_FILE
    linked.unlink()
    linked.symlink_to(valid / calibration.POSE_FILE)
    options = calibration.options(store, 'a/run')
    assert options['default_wheelbase_m'] == 0.257
    candidates = options['poses']
    assert [pose['pose_id'] for pose in candidates] == ['valid']
    assert candidates[0]['base_frame'] == 'base_link'
    assert candidates[0]['pose_frame'] == 'base_link'
    with pytest.raises(ValueError):
        request(store, pose_id='other')
    payload = request(store)
    assert payload['wheelbase_m'] == 0.257
    assert request(store, wheelbase_m=None)['wheelbase_m'] is None
    assert request(store, wheelbase_m=.25)['wheelbase_m'] == .25
    assert calibration.resources(payload) == ['record:a/run', 'pose:valid']
    make_pose(store, 'another-valid', 'a/run')
    with pytest.raises(ValueError, match='複数'):
        request(store)
    assert request(store, pose_id='another-valid')['pose_id'] == 'another-valid'
    write(store.record_root / 'a/run/metadata.yaml', b'changed')
    task = task_with_result()
    with pytest.raises(ValueError, match='選び直し'):
        execute(store, task, 'calibration', payload)
    task.run.assert_not_called()


@pytest.mark.parametrize('eligible, outcome', [(3, 'ok'), (0, 'no_eligible_samples')])
def test_generate_reuse_and_report(store, monkeypatch, eligible, outcome):
    task = task_with_result(eligible)
    def generate(store, task, key, bag, digest):
        make_pose(store, key, bag, digest)

    build = Mock(side_effect=generate)
    full_build = Mock(side_effect=AssertionError('VO のみの生成で地図は不要'))
    monkeypatch.setattr(calibration.calibration_vo, 'build', build)
    monkeypatch.setattr(calibration.offline, 'map_build', full_build)
    job = request(store)
    key = job['pose_id']
    assert job['generate'] and calibration.resources(job) == [
        'record:a/run', 'pose:' + key, 'ros-domain:93', 'offline-mapping']
    result = execute(store, task, 'calibration', job)
    assert result['outcome'] == outcome and result['pose_reused'] is False
    assert result['pose_id'] == key and 'map_id' not in result
    assert not any(store.maps_root.iterdir())
    assert result['pose_frame'] == 'base_link'
    assert '--require-stereo' in task.run.call_args_list[1].args[0]
    assert task.run.call_args.args[0][-2:] == ['--wheelbase-m', '0.257']
    assert task.run.call_args.kwargs['allowed_exit_codes'] == (0, 2)
    entry = calibration.options(store, 'a/run')['runs'][0]
    assert entry['bag'] == 'a/run'
    assert entry['exclusion_reasons'] == {'pico_gap': 4 - eligible}
    assert calibration.artifact(store, 'example', 'response.png').read_bytes() == b'png'
    task = task_with_result()
    task.key = 'second'
    existing = request(store, wheelbase_m=None)
    assert calibration.resources(existing) == ['record:a/run', 'pose:' + key]
    reused = execute(store, task, 'calibration', existing)
    assert reused['pose_reused'] and reused['pose_id'] == key and build.call_count == 1
    assert task.run.call_args.args[0][-1] == '--no-wheelbase'
    assert '--require-stereo' not in task.run.call_args_list[1].args[0]
    with pytest.raises(ValueError, match='別の走行'):
        request(store, reference_run='example')
    if eligible:
        another = request(store, bag='b/run', reference_run='example')
        task.key = 'validation'
        execute(store, task, 'calibration', another)
        assert task.run.call_args.args[0][-1] == str(calibration.artifact(store, 'example', 'summary.json'))


def test_invalid_or_cancelled_jobs_do_not_publish(store, monkeypatch):
    job = request(store)
    task = task_with_result()
    build = Mock()
    monkeypatch.setattr(calibration.calibration_vo, 'build', build)
    task.run.side_effect = ValueError('package missing')
    with pytest.raises(ValueError, match='scripts/build.sh'):
        execute(store, task, 'calibration', job)
    task.run.side_effect = [0, 3]
    with pytest.raises(ValueError, match='bag の事前検査'):
        execute(store, task, 'calibration', job)
    build.assert_not_called()
    task = task_with_result()
    build.side_effect = ValueError('VO 処理が失敗しました')
    full_build = Mock()
    monkeypatch.setattr(calibration.offline, 'map_build', full_build)
    with pytest.raises(ValueError, match='VO 処理が失敗'):
        execute(store, task, 'calibration', job)
    full_build.assert_not_called()
    make_pose(store, 'valid', 'a/run')
    job = request(store)
    task = task_with_result()
    task.check.side_effect = [None, None, None, Cancelled()]
    with pytest.raises(Cancelled):
        execute(store, task, 'calibration', job)
    assert calibration.options(store)['runs'] == []
    assert not (store.result_root / calibration.RUNS / task.key).exists()
    task = task_with_result()
    task.run.side_effect = [0, 0, 2]
    with pytest.raises(ValueError):
        execute(store, task, 'calibration', job)
    assert calibration.options(store)['runs'] == []


def test_frame_association_and_unverified_generation(store, monkeypatch):
    with pytest.raises(ValueError, match='新規生成の設定'):
        request(store, pose_frame='camera_link')
    # 新しい公式処理が証跡を残さない場合も、既定設定から frame を推測しない。
    job = request(store)
    def generate_without_evidence(store, task, key, bag, digest):
        make_pose(store, key, bag, digest, frame=None)

    monkeypatch.setattr(calibration.calibration_vo, 'build', generate_without_evidence)
    with pytest.raises(ValueError, match='証跡がありません'):
        execute(store, task_with_result(), 'calibration', job)
    folder = make_pose(store, 'new', 'b/run')
    with pytest.raises(ValueError, match='生成記録の base_link'):
        request(store, bag='b/run', pose_id='new', pose_frame='camera_link')
    accepted = request(store, bag='b/run', pose_id='new')
    update = read_json(folder / 'mapping.json')
    changed = b'0 1 0 0 0 0 0 1\n'
    (folder / calibration.POSE_FILE).write_bytes(changed)
    update['source']['odom_poses']['sha256'] = sha256(changed).hexdigest()
    atomic_json(folder / 'mapping.json', update)
    with pytest.raises(ValueError, match='生成記録が変わり'):
        execute(store, task_with_result(), 'calibration', accepted)


def test_legacy_artifacts_do_not_prevent_fresh_generation_or_override_new_vo(store):
    legacy_map = make_pose(store, 'same', 'a/run', archive=False)
    legacy = make_pose(store, 'old', 'a/run', legacy=True)
    assert calibration.options(store, 'a/run')['poses'] == []
    assert request(store)['generate'] is True
    with pytest.raises(ValueError, match='元の bag.*再生成'):
        request(store, map_id='same')
    with pytest.raises(ValueError, match='元の bag.*再生成'):
        request(store, pose_id='old')
    make_pose(store, 'same', 'a/run')
    assert [pose['pose_id'] for pose in calibration.options(store, 'a/run')['poses']] == ['same']
    assert request(store)['pose_id'] == 'same' and request(store)['generate'] is False
    with pytest.raises(ValueError, match='一致しません'):
        request(store, bag='b/run', pose_id='same')
    assert (legacy_map / calibration.POSE_FILE).is_file() and (legacy / calibration.POSE_FILE).is_file()


@pytest.mark.parametrize('damage', ['tum', 'path', 'frame', 'base_frame', 'null'])
def test_invalid_pose_record_is_never_treated_as_legacy(store, damage):
    folder = make_pose(store, 'broken', 'a/run')
    path = folder / 'mapping.json'
    doc = read_json(path)
    evidence = doc['source']['odom_poses']
    if damage == 'tum':
        write(folder / calibration.POSE_FILE, b'tampered')
    elif damage == 'path':
        evidence['path'] = '../../elsewhere.tum'
    elif damage == 'frame':
        evidence['frame'] = 'camera link'
    elif damage == 'base_frame':
        doc['source']['inputs']['base_frame'] = 'camera_link'
    else:
        doc['source']['odom_poses'] = None
    atomic_json(path, doc)
    # 別走行にある不正な証跡はこの bag の候補検査に影響しない。
    assert calibration.options(store, 'b/run')['poses'] == []
    with pytest.raises(ValueError, match='校正用 VO 軌跡 broken'):
        calibration.options(store, 'a/run')
    with pytest.raises(ValueError, match='校正用 VO 軌跡 broken'):
        request(store, pose_id='broken', pose_frame='base_link')
    make_pose(store, 'correct', 'a/run')
    options = calibration.options(store, 'a/run')
    assert [pose['pose_id'] for pose in options['poses']] == ['correct']
    assert len(options['warnings']) == 1 and 'broken' in options['warnings'][0]
    assert request(store)['pose_id'] == 'correct'


def test_report_refers_to_same_verified_trajectory(store):
    make_pose(store, 'original', 'a/run')
    task = task_with_result()
    analyze = task.run.side_effect

    def changed_report(argv, **kwargs):
        code = analyze(argv, **kwargs)
        if '--output' in argv:
            path = Path(argv[argv.index('--output') + 1]) / 'summary.json'
            document = read_json(path)
            document['source']['poses_sha256'] = sha256(b'another trajectory').hexdigest()
            atomic_json(path, document)
        return code
    task.run.side_effect = changed_report
    with pytest.raises(ValueError, match='解析結果の入力'):
        execute(store, task, 'calibration', request(store))
    assert not calibration.options(store)['runs']


def test_artifact_whitelist_and_path_boundaries(store):
    make_pose(store, 'valid', 'a/run')
    execute(store, task_with_result(), 'calibration', request(store))
    for run, name in [('example', '../summary.json'), ('../../maps', 'summary.json'), ('example', 'metadata.yaml')]:
        with pytest.raises(ValueError):
            calibration.artifact(store, run, name)
    for args in [dict(bag='../bags/a/run'), dict(pose_id='/tmp'), dict(pose_frame=''), dict(wheelbase_m=float('nan'))]:
        with pytest.raises(ValueError):
            request(store, **args)
    output = store.result_root / calibration.RUNS / 'example'
    (output / 'response.png').unlink()
    (output / 'response.png').symlink_to(output / 'timeseries.csv')
    with pytest.raises(ValueError):
        calibration.artifact(store, 'example', 'response.png')
    assert calibration.options(store)['runs'] == []


def test_ros_child_uses_overlay_environment_without_web_venv(store):
    jobs = Jobs(store)
    atomic_json(jobs.root / 'job.json', dict(id='job', status='starting'))
    task = Task(jobs, 'job')
    child = Mock(pid=123, returncode=2)
    child.poll.return_value = 2
    env = dict(PATH='/web/bin/:/usr/bin', VIRTUAL_ENV='/web', PYTHONPATH='/web/src', ROS_DOMAIN_ID='93')
    with patch('atd_api.jobs.identity', return_value='p'), patch('atd_api.jobs.subprocess.Popen', return_value=child) as spawn:
        assert task.run(['ros2', 'run', 'atd_vehicle_calibration', 'analyze'], env=env, allowed_exit_codes=(0, 2)) == 2
        child_env = spawn.call_args.kwargs['env']
        assert child_env == dict(PATH='/usr/bin', ROS_DOMAIN_ID='93')
        with pytest.raises(ValueError, match='終了コード 2'):
            task.run(['ros2', '--help'], env=env)
    assert env['VIRTUAL_ENV'] == '/web'
