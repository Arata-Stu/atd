import json
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from atd_bringup.monitor import Observations, Recording, configuration, graph, parse_report
from atd_web_bridge import monitor_archive as archive

SESSION = '20261214T090000Z-0123456789ab'
TRANSPORT = dict(edges=[], diagnostics=[])


def report(seq=1, **changes):
    stats = dict(count=2, mean=5, last=7, min=3, max=7, p50=3, p95=7, p99=7, stddev=2)
    stats.update(limit_ms=6., exceeded=1)
    row = dict(name='gyro', topic='/gyro', kind='receive', count=2, hz=2., age_ms=stats,
               duration_ms=None, period_ms=None, ipc=2, dds=0, dropped=0, payload_bps=None)
    row.update(changes)
    return SimpleNamespace(data=json.dumps(dict(session=SESSION, node='/ekf', pid=12, steady_ns=time.monotonic_ns(),
                                              seq=seq, metrics=[row], window_ms=1000.)))


def test_receiver_rejects_stale_other_session_invalid_and_gaps():
    state = Observations(SESSION, dict(gyro=dict(min_hz=5., age_p99_ms=6.)))
    assert parse_report(report().data, 'other') is None
    state.receive(report())
    state.snapshot(TRANSPORT)
    state.receive(report(3, dropped=1))
    state.receive(report(2, dropped=8))
    state.receive(report(4, hz=float('nan')))
    frame = state.snapshot(TRANSPORT)
    row, = frame['metrics']
    assert row['dropped'] == 1 and row['ipc'] == 2 and row['node'] == '/ekf'
    assert len(frame['warnings']) == 5
    assert row['age_ms']['budget']['session'] == dict(count=4, exceeded=2)
    with patch('time.monotonic_ns', return_value=time.monotonic_ns() + 3_000_000_000):
        assert not state.snapshot(TRANSPORT)['metrics']


def test_indexed_history_is_independent_of_monitor_lifetime(tmp_path):
    state = Observations(SESSION, {})
    state.receive(report(kind='publish', ipc=None, dds=None))
    with Recording(tmp_path, SESSION, 'light', 'manual', 0) as record:
        assert archive.status(tmp_path)['frame'] is None
        for i in range(3):
            record.append(state.snapshot(TRANSPORT))
            assert archive.status(tmp_path)['frame']['index'] == i
        with patch('time.time_ns', return_value=time.time_ns() + 4_000_000_000):
            assert not archive.status(tmp_path)['connected']
        assert archive.status(tmp_path, 'other')['frame'] is None
    assert not archive.status(tmp_path)['connected']
    assert archive.sessions(tmp_path)['sessions'][0]['frames'] == 3
    with (record.directory / 'index').open('ab') as file:
        file.write(b'cut')
    assert archive.history(tmp_path, SESSION, 1)['frame']['metrics'][0]['age_ms']['p99'] == 7
    with pytest.raises(ValueError):
        archive.history(tmp_path, SESSION, 3)
    with pytest.raises(FileExistsError):
        Recording(tmp_path, SESSION, 'trace', 'manual', 0)


def test_mixed_archive_orders_by_start_and_reads_long_latest(tmp_path):
    newest = '2026-12-16_00-01-02_' + 'a' * 40 + '_diagnostic_0123456789ab'
    with patch('time.time_ns', return_value=1000000):
        with Recording(tmp_path, SESSION, 'light', 'manual', 0):
            pass
    with Recording(tmp_path, newest, 'diagnostic', 'a' * 40, 0) as record:
        record.append({})
        assert archive.status(tmp_path)['frame']['session'] == newest
        assert [r['id'] for r in archive.sessions(tmp_path)['sessions']] == [newest, SESSION]


def test_storage_limits_and_symlinks(tmp_path):
    with Recording(tmp_path, SESSION, 'light', 'manual', 10**20) as record:
        with pytest.raises(OSError):
            record.append({})
    assert archive.sessions(tmp_path)['sessions'][0]['frames'] == 0
    for bad in ('..', '/etc', SESSION + '/..'):
        with pytest.raises(ValueError):
            archive.history(tmp_path, bad, 0)
    other = SESSION[:-1] + 'c'
    (tmp_path / other).symlink_to(tmp_path / SESSION)
    with pytest.raises(ValueError):
        archive.history(tmp_path, other, 0)
    assert len(archive.sessions(tmp_path)['sessions']) == 1


def test_graph_only_uses_graph_cache():
    node = Mock()
    node.get_publishers_info_by_topic.return_value = [
        SimpleNamespace(node_namespace='/camera', node_name='camera', topic_type='Image')]
    node.get_subscriptions_info_by_topic.return_value = [
        SimpleNamespace(node_namespace='/', node_name='ftg', topic_type='Image')]
    edge, = graph(node, {'/depth'})
    assert edge['publisher'] == '/camera/camera' and edge['subscriber'] == '/ftg'
    assert edge['transport'] == 'Unknown' and edge['hz'] is None
    node.create_subscription.assert_not_called()


def test_configuration_limits(tmp_path):
    path = tmp_path / 'monitor.yaml'
    path.write_text('limits: {gyro: {min_hz: 350}}')
    assert configuration(path)[1]['gyro']['min_hz'] == 350
    for content in ('limits: {gyro: {min_hz: .nan}}', 'limits: {gyro: {max_age: 12}}', 'reserve_mib: -1'):
        path.write_text(content)
        with pytest.raises(ValueError):
            configuration(path)


def test_budget_windows_exclude_old_and_duplicate_reports():
    state = Observations(SESSION, {'gyro': {'age_p99_ms': 6}})
    for seq, second in enumerate((0, 1, 10, 61), start=1):
        with patch('time.monotonic_ns', return_value=second * 1_000_000_000):
            state.receive(report(seq))
            state.receive(report(seq))
            state.snapshot(TRANSPORT)
            row, = state.snapshot(TRANSPORT)['metrics']
    assert row['age_ms']['budget'] == {
        'last10': dict(count=2, exceeded=1), 'last60': dict(count=4, exceeded=2),
        'session': dict(count=8, exceeded=4)}


def test_light_process_only_subscribes_to_statistics_and_diagnostics(tmp_path, monkeypatch):
    import sys
    from atd_bringup import monitor
    node = Mock()
    node.get_topic_names_and_types.return_value = [('/camera/camera/depth/image_rect_raw', ['Image'])]
    node.get_publishers_info_by_topic.return_value = []
    node.get_subscriptions_info_by_topic.return_value = []
    ros = Mock()
    ros.create_node.return_value = node
    stubs = {'rclpy': ros, 'rclpy.executors': SimpleNamespace(ExternalShutdownException=KeyboardInterrupt),
             'rclpy.qos': SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
             'std_msgs.msg': SimpleNamespace(String=object), 'diagnostic_msgs.msg': SimpleNamespace(DiagnosticArray=object)}
    monkeypatch.setattr(archive, 'ROOT', tmp_path)
    monkeypatch.setattr(sys, 'argv', ['communication_monitor', 'manual', '0'])
    for key, value in dict(ATD_MONITORING_SESSION=SESSION, ATD_MONITORING='light', ATD_SERIAL_ACCESS='1',
                           ATD_MONITORING_DISCOVERY='0', ATD_MONITORING_LIMITS='{}').items():
        monkeypatch.setenv(key, value)

    def spin(_node):
        inputs = {call.args[1]: call.args[2] for call in node.create_subscription.call_args_list}
        assert set(inputs) == {monitor.TOPIC, '/diagnostics', '/system/jetson/diagnostics'}
        inputs[monitor.TOPIC](report())
        node.create_timer.call_args.args[1]()
        assert archive.status(tmp_path)['frame']['metrics'][0]['name'] == 'gyro'

    ros.spin.side_effect = spin
    with patch.dict(sys.modules, stubs):
        monitor.main()
    node.destroy_node.assert_called_once()
    assert not archive.status(tmp_path)['connected']
    assert archive.history(tmp_path, SESSION, 0)['frame']['profile'] == 'manual'


def test_camera_sdk_rates_are_separate_from_ros_delivery():
    state = Observations(SESSION, {})
    def ingress(sec, count):
        fields = dict(expected_fps=90, callback_frames=count, device_counter_frames=count,
                      missing_counter_slots=2, device_timestamp_gaps=0, device_timestamp_frames=count)
        status = SimpleNamespace(name='infra1 SDK ingress', level=0, hardware_id='id',
                                 values=[SimpleNamespace(key=k, value=str(v)) for k, v in fields.items()])
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)), status=[status])
        with patch('time.time_ns', return_value=sec * 1_000_000_000):
            state.receive_camera(msg, b'id')

    ingress(1, 10)
    ingress(2, 99)
    snapshot = state.snapshot(TRANSPORT)
    assert snapshot['camera'][0]['received_hz'] == 89
    assert snapshot['metrics'] == []
