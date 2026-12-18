"""ROS/GPU を使わない別 bag 検証の入出力・時刻・失敗状態の回帰テスト。"""
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from atd_localization import assets, bag_source, replay
from atd_mapping.replay_dds import select_replay_dds
from atd_localization.replay_inputs import camera_signature, independent_bag, stereo_window
from atd_localization.replay_report import TrackingReport


def bag(root, name, start):
    folder = root / name
    folder.mkdir(parents=True)
    metadata = dict(rosbag2_bagfile_information=dict(storage_identifier='mcap', starting_time=dict(nanoseconds_since_epoch=start),
                    duration=dict(nanoseconds=10**9), topics_with_message_count=[]))
    data = yaml.safe_dump(metadata).encode()
    (folder / 'metadata.yaml').write_bytes(data)
    return hashlib.sha256(data).hexdigest()


def test_replay_transport_defaults_to_shm_and_allows_udp_override(tmp_path, monkeypatch):
    project, config = tmp_path / 'repo', tmp_path / 'config'
    config.mkdir()
    udp = config / 'fastdds.xml'
    shm = project / 'docker/gazebo_monza/fastdds.xml'
    shm.parent.mkdir(parents=True)
    for path in (udp, shm):
        path.write_text('<dds/>')
    monkeypatch.setenv('ATD_PROJECT_DIR', str(project))
    monkeypatch.setenv('ATD_DDS_CONFIG_DIR', str(config))
    monkeypatch.setenv('FASTDDS_DEFAULT_PROFILES_FILE', str(udp))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ATD_REPLAY_DDS', raising=False)
    select_replay_dds()
    assert os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] == str(shm)
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'

    monkeypatch.setenv('ATD_REPLAY_DDS', 'udp')
    select_replay_dds()
    assert os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] == str(udp)
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'
    monkeypatch.setenv('ATD_REPLAY_DDS', 'shm')
    select_replay_dds()
    assert os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] == str(shm)
    monkeypatch.setenv('ATD_REPLAY_DDS', 'typo')
    with pytest.raises(ValueError, match='ATD_REPLAY_DDS'):
        select_replay_dds()


def test_separate_recording_detects_duplicate_and_rewritten_metadata(tmp_path):
    source = 'day1/run'
    digest = bag(tmp_path, source, 10)
    bag(tmp_path, 'copy/renamed', 10)
    other = bag(tmp_path, 'day2/run', 20)
    for relative in (source, 'copy/renamed'):
        with pytest.raises(ValueError, match='別走行'):
            independent_bag(tmp_path, relative, source, digest)
    with (tmp_path / 'copy/renamed/metadata.yaml').open('a') as stream:
        stream.write('# changed\n')
    with pytest.raises(ValueError, match='同一'):
        independent_bag(tmp_path, 'copy/renamed', source, digest)
    assert independent_bag(tmp_path, 'day2/run', source, digest) == (tmp_path / 'day2/run', other)
    with pytest.raises(ValueError, match='相対パス'):
        independent_bag(tmp_path, '../escape', source, digest)


def test_observed_stereo_clock_and_calibration():
    m = 1_000_000
    result = stereo_window([10*m, 20*m, 30*m, 40*m], [2*m, 21*m, 33*m, 52*m])
    assert result == dict(stereo_pairs=2, first_stamp_ns=21*m, last_stamp_ns=33*m, left_images=4,
                          right_images=4, largest_pair_gap_s=.012)
    with pytest.raises(ValueError, match='ステレオ観測'):
        stereo_window([m, 2*m], [20*m, 21*m])
    info = SimpleNamespace(k=[1.]*9, p=[1.]*12, r=[1.]*9, d=[], distortion_model='plumb_bob')
    assert camera_signature(info)
    info.k[0] = 0.
    with pytest.raises(ValueError, match='未校正'):
        camera_signature(info)


def test_coverage_only_counts_distinct_fresh_samples_in_same_episode():
    n = 10**9
    evidence = dict(first_stamp_ns=n, last_stamp_ns=5*n)
    stats = TrackingReport(evidence, max_gap_s=.6, tail_tolerance_s=.1)
    assert stats.summary()['outcome'] == 'no_tracking'
    value = (0., 0., 0., 0., 0., 0., 1., .8, .1)
    def pose(stamp, epoch=0):
        return stats.observe('run', epoch, 'tracking', '', int(stamp*n), value)
    assert pose(1.5)
    assert not pose(1.5)
    pose(2.)
    stats.observe('run', 1, 'lost', 'lost', int(2.25*n))
    assert stats.summary()['outcome'] == 'partial_tracking'
    pose(2.5, 1)
    pose(4.5, 1)
    pose(5., 1)
    result = stats.summary()
    assert result['outcome'] == 'tracked_to_end' and result['pose_samples'] == 5
    assert result['tracking_time_fraction'] == .25 and result['first_tracking_delay_s'] == .5
    assert len(result['tracking_intervals']) == 3
    with pytest.raises(ValueError, match='セッション'):
        stats.observe('another', 1, 'lost', '', 5*n)
    with pytest.raises(ValueError, match='逆行'):
        pose(4., 1)
    with pytest.raises(ValueError, match='区間外'):
        pose(6., 1)


@pytest.mark.parametrize('status, code', [('tracking', 0), ('lost', 2), ('error', 1)])
@pytest.mark.parametrize('mode_args,source,frequency', [
    ([], 'cuvslam', None),
    (['--map-correction-source', 'vgl'], 'vgl', 1.),
    (['--map-correction-source', 'vgl', '--vgl-frequency', '0'], 'vgl', 0.),
    (['--rviz'], 'cuvslam', None),
    (['--ekf-dropout', '.5', '--ekf-dropout-start', '0'], 'cuvslam', None),
    (['--ekf-dropout', '0', '--rviz'], 'cuvslam', None),
    (['--map-correction-source', 'vgl', '--rviz'], 'vgl', 1.),
    (['--tracking', 'gyro_z'], 'cuvslam', None),
    (['--tracking', 'gyro_z', '--slam-correction', 'legacy'], 'cuvslam', None),
    (['--tracking', 'gyro_z', '--map-correction-source', 'vgl'], 'vgl', 1.),
])
def test_cli_runs_common_launch_and_persists_outcome(tmp_path, monkeypatch, status, code,
                                                    mode_args, source, frequency):
    gyro = 'gyro_z' in mode_args
    correction = None
    if gyro:
        monkeypatch.setattr(bag_source, 'gyro_topic', lambda _: '/camera/camera/gyro/sample')
        if source == 'cuvslam':
            correction = 'legacy' if '--slam-correction' in mode_args else 'C'
    project = Path(__file__).resolve().parents[4]
    monkeypatch.setenv('ATD_PROJECT_DIR', str(project))
    monkeypatch.delenv('ATD_REPLAY_DDS', raising=False)
    monkeypatch.delenv('FASTDDS_DEFAULT_PROFILES_FILE', raising=False)
    monkeypatch.delenv('ROS_AUTOMATIC_DISCOVERY_RANGE', raising=False)
    records = tmp_path / 'record'
    source_hash = bag(records, 'a/run', 1)
    bag(records, 'b/run', 2)
    results = tmp_path / 'results'
    hdmap = results / 'maps/course/hdmap/map.json'
    hdmap.parent.mkdir(parents=True)
    hdmap.write_bytes(b'{"id":"course","frame":"map","lines":{}}')
    meta = dict(map_id='course', map_sha256='a'*64, hdmap_sha256=hashlib.sha256(hdmap.read_bytes()).hexdigest(), source_bag='a/run',
                source_metadata_sha256=source_hash, input_shape=[1,3,480,640])
    monkeypatch.setattr(assets, 'map_metadata', lambda *_: meta)
    window = dict(first_stamp_ns=10**9, last_stamp_ns=15*10**8)
    monkeypatch.setattr(replay, 'inspect_inputs', lambda *args: (['/left', '/right', '/left_info', '/right_info', '/tf_static'], .5, window))
    from unittest.mock import Mock
    viewer = Mock()
    start = Mock(return_value=viewer)
    stop = Mock()
    monkeypatch.setattr(replay, 'start_rviz', start)
    monkeypatch.setattr(replay, 'stop', stop)
    def fake_ros(args, resolved, replay_bag, topics, duration, report, output, *, rviz, ekf=None):
        assert (ekf is not None) == (args.rviz or args.ekf_dropout is not None)
        assert rviz is (viewer if args.rviz else None)
        assert resolved == meta and replay_bag == records / 'b/run'
        launch = replay.launch_command(args.results_root, args.map_id, args.engine_dir, replay_bag, args.rate, 'player',
                                       map_correction_source=args.map_correction_source, vgl_frequency=args.vgl_frequency,
                                       rviz=rviz is not None, tracking=args.tracking, slam_correction=args.slam_correction)
        assert [a for a in launch if a.startswith('slam_correction:=')] == (
            ['slam_correction:=' + correction] if correction else [])
        assert ('visualize_landmarks:=true' in launch) == (args.rviz and source == 'cuvslam')
        assert launch[1:4] == ['launch','atd_localization','localization.launch.py'] and 'use_sim_time:=true' in launch
        assert {'replay_bag:=' + str(replay_bag), 'replay_rate:=1.0', 'replay_player_name:=player',
                'map_correction_source:=' + source} <= set(launch)
        if frequency is not None:
            assert f'vgl_frequency:={frequency}' in launch
        assert not {'/tf','/localization/status','/vehicle/command','/clock'} & set(topics)
        if status == 'error':
            raise ValueError('launch failed')
        report.observe('run', 0, status, '', 10**9, [0., .2] if status == 'tracking' else None)
        if status == 'tracking':
            report.observe('run', 0, status, '', 15*10**8, [1., .2])
        return dict(sensor_input_transport='ros2_intra_process', bag_input=dict(
            before_replay=dict(left_intra_readers=2, right_intra_readers=2)))
    monkeypatch.setattr(replay, 'run_ros', fake_ros)
    run_id = ('2026-12-16_12-34-56_' if status == 'tracking' else '') + 'a' * 32
    report_file = results / 'runs/localization' / run_id / 'report.json'
    def check_saved_before_closing():
        assert json.loads(report_file.read_text())['outcome'] in ('tracked_to_end', 'no_tracking')
    viewer.wait.side_effect = check_saved_before_closing
    args = ['--map', 'course', '--bag', 'b/run', '--run-id', run_id,
            '--results-root', str(results), '--record-root', str(records), *mode_args]
    if not gyro:
        args.extend(['--tracking', 'visual'])
    assert replay.main(args) == code
    if '--rviz' in args:
        start.assert_called_once_with(95)
        stop.assert_called_once_with(viewer)
        assert viewer.wait.call_count == (0 if status == 'error' else 1)
    else:
        start.assert_not_called()
    [path] = (results / 'runs/localization').glob('*/report.json')
    assert path.parent.name == run_id
    result = json.loads(path.read_text())
    assert (path.parent / 'hdmap.json').read_bytes() == hdmap.read_bytes()
    assert result['outcome'] == {'tracking':'tracked_to_end','lost':'no_tracking','error':'failed'}[status]
    if '--ekf-dropout' in args and status != 'error':
        assert result['ekf_dropout']['duration_s'] == float(args[args.index('--ekf-dropout') + 1])
        assert result['ekf_dropout']['issue'] == 'bag に RPM＋IMU EKF の観測がありません。'
    if status == 'error':
        assert 'sensor_input_transport' not in result
    else:
        assert result['sensor_input_transport'] == 'ros2_intra_process'
        assert result['bag_input']['before_replay']['left_intra_readers'] == 2
    assert result['map_correction_source'] == source
    assert result.get('vgl_frequency_hz') == frequency
    assert result['tracking'] == ('gyro_z' if gyro else 'vo')
    assert result.get('slam_correction') == correction
    assert ('slam_correction' in result) == bool(correction)
    profile = project / 'docker/gazebo_monza/fastdds.xml'
    assert result['dds_profile']['path'] == str(profile)
    assert result['dds_profile']['sha256'] == hashlib.sha256(profile.read_bytes()).hexdigest()
    assert result['bag'] == 'b/run' and result['source_metadata_sha256'] == source_hash
    assert replay.main(args) == 1
    assert json.loads(path.read_text()) == result
    assert replay.main(['--map','course','--bag','a/run','--results-root',str(results),'--record-root',str(records)]) == 1


def test_inspect_bag_reads_real_topic_contract_and_refuses_frame_mismatch(tmp_path, monkeypatch):
    import sys
    from atd_localization.replay_inputs import inspect_inputs
    workflow = dict(left_image='/l', right_image='/r', left_info='/li', right_info='/ri',
                    base_frame='base_link', left_frame='left_optical', right_frame='right_optical', tf_static='/tf_static')
    workflow['left_info'] = '/camera/camera/infra1/camera_info'
    workflow['right_info'] = '/camera/camera/infra2/camera_info'
    description = dict(workflow=workflow, input_shape=[1, 3, 480, 640])
    class Image:
        pass
    class CameraInfo:
        pass
    class TFMessage:
        pass
    def h(frame, tick):
        return SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=10, nanosec=tick))
    def camera(frame, tick):
        return SimpleNamespace(header=h(frame,tick), height=480, width=640, k=[1.]*9,
                               p=[1.]*12, r=[1.]*9, d=[], distortion_model='plumb_bob')
    raw = [('/tf_static', SimpleNamespace(transforms=[
        SimpleNamespace(header=h('base_link',0), child_frame_id=workflow[k])
        for k in ('left_frame', 'right_frame')]))]
    for side in ('left','right'):
        frame = workflow[side+'_frame']
        for tick in (0, 20_000_000):
            for kind in ('image', 'info'):
                raw.append((workflow[f'{side}_{kind}'],camera(frame, tick)))
    types = dict.fromkeys(['/l','/r'],'sensor_msgs/msg/Image')
    types.update(dict.fromkeys([workflow['left_info'], workflow['right_info']], 'sensor_msgs/msg/CameraInfo'))
    types['/tf_static'] = 'tf2_msgs/msg/TFMessage'
    counts = [dict(topic_metadata=dict(name=topic,type=kind), message_count=sum(t==topic for t,_ in raw)) for topic,kind in types.items()]
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=dict(
        storage_identifier='mcap', duration=dict(nanoseconds=1000000000), topics_with_message_count=counts))))
    class Reader:
        def open(self, storage, converter):
            assert storage.uri == str(tmp_path)
        def set_filter(self, filtering):
            self.records = [(topic,msg,0) for topic,msg in raw if topic in filtering.topics]
            self.index = 0
        def has_next(self):
            return self.index < len(self.records)
        def read_next(self):
            self.index += 1
            return self.records[self.index-1]
    monkeypatch.setitem(sys.modules,'rosbag2_py',SimpleNamespace(StorageOptions=SimpleNamespace, SequentialReader=Reader,
        ConverterOptions=lambda *_:None, StorageFilter=SimpleNamespace))
    monkeypatch.setitem(sys.modules,'sensor_msgs.msg',SimpleNamespace(CameraInfo=CameraInfo, Image=Image))
    monkeypatch.setitem(sys.modules,'tf2_msgs.msg',SimpleNamespace(TFMessage=TFMessage))
    monkeypatch.setitem(sys.modules,'rclpy.serialization',SimpleNamespace(deserialize_message=lambda data,cls:data))
    topics, duration, evidence = inspect_inputs(tmp_path, description)
    assert set(topics) == set(types) and duration == 1 and evidence['stereo_pairs'] == 2
    raw[-1][1].header.frame_id = 'unexpected'
    with pytest.raises(ValueError, match='入力フレーム') as mismatch:
        inspect_inputs(tmp_path, description)
    assert workflow['right_info'] in str(mismatch.value)
    assert "地図: frame_id='right_optical', 640x480" in str(mismatch.value)
    assert "bag: frame_id='unexpected', 640x480" in str(mismatch.value)
    raw[-1][1].header.frame_id = 'right_optical'
    raw[-1][1].width = 848
    with pytest.raises(ValueError, match="bag: frame_id='right_optical', 848x480"):
        inspect_inputs(tmp_path, description)
    raw[-1][1].width = 640
    raw[-1][1].header.frame_id = 'left_optical'
    with pytest.raises(ValueError, match='入力フレーム'):
        inspect_inputs(tmp_path, description)
    for topic, message in raw:
        if topic == workflow['right_info']:
            message.p[3] = -34.
    assert inspect_inputs(tmp_path, description)[2]['realsense_right_info_in_left_frame'] == 1
    raw[-2][1].header.frame_id = 'left_optical'
    with pytest.raises(ValueError, match='入力フレーム.* /r '):
        inspect_inputs(tmp_path, description)
    raw[-2][1].header.frame_id = 'right_optical'
    raw[0][1].transforms.pop()
    with pytest.raises(ValueError, match='Missing static TF'):
        inspect_inputs(tmp_path, description)


def test_fixed_map_paused_player_waits_for_slam_vgl_and_monitor_on_remapped_topics(monkeypatch):
    import sys
    from unittest.mock import Mock

    workflow = dict(left_image='/l', right_image='/r', left_info='/li', right_info='/ri', tf_static='/tf_static')
    topic_types = dict.fromkeys(('/l', '/r'), 'sensor_msgs/msg/Image')
    topic_types.update(dict.fromkeys(('/li', '/ri'), 'sensor_msgs/msg/CameraInfo'))
    topic_types['/localization/pose_hint'] = 'geometry_msgs/msg/PoseWithCovarianceStamped'
    topic_types.update({'/tf_static': 'tf2_msgs/msg/TFMessage', '/clock': 'rosgraph_msgs/msg/Clock'})
    def endpoint(name, topic, qos=True):
        return SimpleNamespace(node_name=name, node_namespace='/', topic_type=topic_types[topic], qos_profile=qos)
    pubs = {t: [endpoint('player', t)] for t in topic_types}
    for topic in ('/l', '/r', '/li', '/ri'):
        pubs[topic] = [endpoint('atd_sensor_bag_input', topic)]
    pubs['/localization/pose_hint'] = [endpoint('visual_global_localization', '/localization/pose_hint')]
    pubs['/tf_static'].append(endpoint('visual_slam', '/tf_static'))
    subs = {t: [endpoint(n, t) for n in ('visual_slam', 'visual_global_localization', 'atd_localization_monitor')]
            for t in topic_types}
    subs['/tf_static'] = [endpoint('transform_listener_impl_12', '/tf_static')]
    node = Mock()
    node.get_service_names_and_types.return_value = []
    node.get_publishers_info_by_topic.side_effect = pubs.__getitem__
    node.get_subscriptions_info_by_topic.side_effect = subs.__getitem__
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(QoSCompatibility=SimpleNamespace(ERROR=False),
                        qos_check_compatible=lambda pub, sub: (pub == sub, '')))
    assert not replay.validation_connections(node, '/player', workflow)
    for cloud in ('/visual_slam/vis/landmarks_cloud', '/visual_slam/vis/localizer_map_cloud'):
        topic_types[cloud] = 'sensor_msgs/msg/PointCloud2'
        pubs[cloud] = [endpoint('visual_slam', cloud)]
        subs[cloud] = [endpoint('rviz2', cloud)]
    assert not replay.validation_connections(node, '/player', workflow, rviz=True)
    subs['/visual_slam/vis/localizer_map_cloud'] = []
    assert any('localizer_map_cloud' in issue and '/rviz2' in issue for issue in
               replay.validation_connections(node, '/player', workflow, rviz=True))
    # The VO-only node intentionally has no subscription to the VGL hint.
    subs['/localization/pose_hint'] = [endpoint('atd_localization_monitor', '/localization/pose_hint')]
    assert not replay.validation_connections(node, '/player', workflow, map_correction_source='vgl', rviz=True)
    assert any('/localization/pose_hint' in i and '/visual_slam' in i
               for i in replay.validation_connections(node, '/player', workflow))
    subs['/li'][-1].qos_profile = False
    subs['/r'] = [endpoint('visual_slam', '/r')]
    issues = replay.validation_connections(node, '/player', workflow)
    assert any('/li' in i and 'atd_localization_monitor' in i and 'QoS' in i for i in issues)
    assert any('/r' in i and 'visual_global_localization' in i for i in issues)
    pubs['/l'].append(endpoint('separate_bag_player', '/l'))
    with pytest.raises(RuntimeError, match='競合'):
        replay.validation_connections(node, '/player', workflow)


@pytest.mark.parametrize('options', [
    ['--vgl-frequency', '1'],
    ['--map-correction-source', 'vgl', '--vgl-frequency', '-1'],
    ['--map-correction-source', 'vgl', '--vgl-frequency', 'nan'],
])
def test_rejects_invalid_vgl_frequency(options):
    with pytest.raises(SystemExit) as exc:
        replay.main(options)
    assert exc.value.code == 2


def test_saved_map_ekf_keeps_one_alignment_and_breaks_unobserved_jumps(tmp_path, monkeypatch):
    from atd_localization import replay_ekf

    start = 10_000_000_000
    samples = [(start + offset, frame, (x, 0., 0.)) for offset, frame, x in (
        (0, 'first', 0.), (100_000_000, 'first', 1.), (200_000_000, 'first', 2.),
        (600_000_000, 'first', 6.), (700_000_000, 'first', 7.),
        (800_000_000, 'second', 0.), (900_000_000, 'second', 1.),
    )]
    monkeypatch.setattr(replay_ekf, 'load_metadata', lambda _: {})
    monkeypatch.setattr(replay_ekf, 'recorded_ekf', lambda *_: samples)
    rows = ['stamp_ns,x_m,y_m,z_m,qx,qy,qz,qw']
    for offset, x in [(50_000_000, 10.5), (600_000_000, 50.), (800_000_000, 20.)]:
        rows.append(f'{start + offset},{x},3,0,0,0,0,1')
    (tmp_path / 'trajectory.csv').write_text('\n'.join(rows) + '\n')

    assert replay_ekf.save_overlay(tmp_path, tmp_path, {
        'first_stamp_ns': start, 'last_stamp_ns': start + 900_000_000
    }) == {'ekf_trajectory': 'ekf.json',
           'ekf_corrected_issue': '同じ EKF 区間に対応する地図上の姿勢が 2 点以上必要です。'}
    assert json.loads((tmp_path / 'ekf.json').read_text()) == [
        [[11., 3.], [12., 3.]], [[16., 3.], [17., 3.]], [[20., 3.], [21., 3.]]
    ]


def test_saved_map_ekf_fits_position_and_heading_using_multiple_map_fixes():
    from math import pi
    from atd_localization.replay_ekf import corrected_path

    step = 100_000_000
    samples = [(i * step, 'ekf', (i / 10., 0., 0.)) for i in (*range(41), 44, 45)]
    fixes = [(5 * step // 2, (10., 3.25, pi / 2)),
             (20 * step, (10., 5.5, pi / 2)),
             (40 * step, (10., 8., pi / 2)),
             (45 * step, (20., 10., 0.))]
    (points,) = corrected_path(samples, fixes, 0, 45 * step)
    assert len(points) == 39   # Includes the interpolated first fix and ends before the EKF gap.
    assert [x for x, _ in points] == pytest.approx([10.] * len(points))
    assert 3.25 < points[0][1] < 3.75
    assert 7.5 < points[-1][1] < 8.
    assert all(0 < b[1] - a[1] < .2 for a, b in zip(points, points[1:]))


def test_saved_map_replay_uses_gyro_z_by_default_and_accepts_explicit_zero():
    args = ('/results', 'course', '', '/bags/test', 1., 'player')
    default = replay.launch_command(*args)
    assert 'tracking:=gyro_z' in default
    assert 'slam_correction:=C' in default
    assert 'slam_correction:=legacy' in replay.launch_command(*args, slam_correction='legacy')
    assert not any(a.startswith('gyro_bias_rad_s:=') for a in default)
    assert 'gyro_bias_rad_s:=0.0' in replay.launch_command(*args, gyro_bias_rad_s=0.)
    assert 'tracking:=visual' in replay.launch_command(*args, tracking='visual')


def test_default_correction_only_applies_to_gyro_z_with_cuvslam(monkeypatch):
    monkeypatch.setattr(replay, 'validate', lambda args, _: args.slam_correction)
    assert replay.main([]) == 'C'
    assert replay.main(['--tracking', 'visual']) is None
    assert replay.main(['--map-correction-source', 'vgl']) is None


@pytest.mark.parametrize('mode', ['legacy', 'A', 'B', 'C', 'D'])
def test_slam_correction_only_for_gyro_z_with_cuvslam(mode, monkeypatch):
    monkeypatch.setattr(replay, 'validate', lambda args, _: args.slam_correction)
    assert replay.main(['--slam-correction', mode]) == mode
    for other in (['--tracking', 'visual'], ['--map-correction-source', 'vgl']):
        with pytest.raises(SystemExit) as exc:
            replay.main([*other, '--slam-correction', mode])
        assert exc.value.code == 2


def test_slam_correction_checks_running_component():
    replay.check_slam_correction(None, {})
    replay.check_slam_correction('legacy', {'slam_correction': 'legacy', 'fixed_map_poses': 'true'})
    replay.check_slam_correction('B', {'slam_correction': 'B', 'fixed_map_poses': 'true'})
    for diagnostic in ({}, {'slam_correction': 'B'}, {'slam_correction': 'B', 'fixed_map_poses': 'false'},
                       {'slam_correction': 'D', 'fixed_map_poses': 'true'}):
        with pytest.raises(ValueError, match='atd dev --build'):
            replay.check_slam_correction('B', diagnostic)
