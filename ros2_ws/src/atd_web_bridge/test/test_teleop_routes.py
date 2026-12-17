"""Bridge dispatch contract with in-process service fakes, without ROS I/O."""
import importlib
import json
import sys
import tempfile
import threading
import types
import unittest
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock, patch

from atd_web_bridge.core import Cache, TeleopProfileStore


def load_bridge_module():
    names = {
        'rclpy': {}, 'rclpy.parameter': {'Parameter': object},
        'atd_localization.observation_node': {'ObservationNode': object},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'rcl_interfaces': {}, 'rcl_interfaces.msg': {'ParameterDescriptor': object},
        'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': object},
        'geometry_msgs': {}, 'geometry_msgs.msg': {'PoseStamped': object, 'TwistStamped': object},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'Joy': object},
        'std_msgs': {}, 'std_msgs.msg': {'String': object},
        'std_srvs': {}, 'std_srvs.srv': {
            'SetBool': types.SimpleNamespace(Request=lambda **kw: types.SimpleNamespace(**kw)),
            'Trigger': types.SimpleNamespace(Request=lambda: types.SimpleNamespace())},
    }
    modules = {}
    for name, attributes in names.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    with patch.dict(sys.modules, modules):
        return importlib.import_module('atd_web_bridge.node')


class TeleopRouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bridge = load_bridge_module()

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.node = object.__new__(self.bridge.BridgeNode)
        self.node.cache = Cache()
        self.node.operation_lock = threading.RLock()
        self.node.observation_lock = threading.Lock()
        self.node.identity = {'instance_id': 'test_bridge'}
        self.node.teleop_profiles = TeleopProfileStore(Path(self.folder.name) / 'teleop.yaml')
        self.clients = {name: Mock() for name in ('configure', 'reload')}
        for client in self.clients.values():
            client.wait_for_service.return_value = True
            client.call_async.return_value = types.SimpleNamespace(success=True, message='accepted')
        self.node.teleop_clients = self.clients
        self.node.wait = lambda future: future
        self.profile = self.node.teleop_profiles.read()['profile']
        self.profile['axes']['steering']['axis'] = 'left_x'
        self.profile['axes']['throttle']['axis'] = 'r2'

    def dispatch(self, path, method, body=None):
        return self.node.dispatch(path, method, {'instance_id': 'test_bridge', **(body or {})})

    def test_parameter_services_construct_typed_requests_for_native_client(self):
        kinds = ('DescribeParameters', 'GetParameters', 'ListParameters', 'SetParametersAtomically')
        srv = types.ModuleType('rcl_interfaces.srv')
        for kind in kinds:
            setattr(srv, kind, types.SimpleNamespace(Request=types.SimpleNamespace))
        observer = Mock()
        observer.create_client.side_effect = lambda kind, name: Mock(srv_type=kind, srv_name=name)
        with patch.dict(sys.modules, {'rcl_interfaces.srv': srv}):
            clients = self.bridge.ParameterServices(observer, '/atd_teleop_node')
        clients.call('list_parameters', prefixes=[], depth=0)
        clients.call('set_parameters_atomically', parameters=[types.SimpleNamespace(name='x')])
        for endpoint in ('list_parameters', 'describe_parameters', 'get_parameters', 'set_parameters_atomically'):
            self.assertEqual(clients.clients[endpoint].srv_name, '/atd_teleop_node/' + endpoint)
        listed = clients.clients['list_parameters'].call_async.call_args.args[0]
        self.assertEqual((listed.prefixes, listed.depth), ([], 0))
        update = clients.clients['set_parameters_atomically'].call_async.call_args.args[0]
        self.assertEqual([parameter.name for parameter in update.parameters], ['x'])

    def test_speed_table_goes_to_one_monitor_bound_to_the_current_bridge(self):
        route = '/live/speed-table'
        table = dict(run_id='run', proposal_sha256='d'*64)
        client = self.node.speed_table_client = Mock()
        client.srv_name = '/control/set_speed_table'
        client.srv_type.Request = types.SimpleNamespace
        client.wait_for_service.return_value = True
        client.call_async.return_value = types.SimpleNamespace(saved=True, **table)
        self.node.count_services = Mock(return_value=1)
        with self.assertRaises(ValueError):
            self.dispatch(route, 'PUT', dict(instance_id='other', table=table))
        self.node.count_services.return_value = 2
        with self.assertRaises(ValueError):
            self.dispatch(route, 'PUT', dict(table=table))
        client.call_async.assert_not_called()
        self.node.count_services.return_value = 1
        self.assertEqual(self.dispatch(route, 'PUT', dict(table=table)), dict(saved=True, **table))
        self.assertEqual(json.loads(client.call_async.call_args.args[0].table_json), table)
        client.call_async.return_value.proposal_sha256 = 'f'*64
        with self.assertRaises(ValueError):
            self.dispatch(route, 'PUT', dict(table=table))

    def prepare_live(self):
        node = self.node
        node.ftg_events = self.bridge.FtgEvents()
        node.gyro_monitor = self.bridge.GyroMonitor(node)
        node.auto_drive = self.bridge.AutoDriveWindow()
        node.jetson_load = self.bridge.JetsonLoadWindow(node.cache.fresh_s)
        node.speed_window = self.bridge.SpeedWindow(node.cache)
        node.settings = {key + '_topic': '/' + key for key in
                         ('localization', 'planning', 'control', 'speed_control', 'auto_drive', 'odometry', 'pose', 'velocity',
                          'rpm_imu_odometry', 'jetson_diagnostics', 'joy_status', 'joy_drive_status', 'pico_status', 'ftg_preview',
                          'ftg_drive', 'ftg_decision')}
        node.settings['joy_node'] = '/atd_joy_node'
        node.count_publishers = lambda _: 0
        node.get_clock = Mock()
        node.get_clock().now().nanoseconds = 100_000_000_000
        node.nodes = lambda: []
        endpoint = types.SimpleNamespace(node_name='atd_auto_drive', node_namespace='/', endpoint_gid=b'writer')
        node.get_publishers_info_by_topic = Mock(return_value=[endpoint])
        return endpoint

    def test_live_rpm_imu_speed_is_independent_of_vslam_and_expires(self):
        self.prepare_live()
        node = self.node
        node.identity['environment'] = 'jetson'
        ekf = types.SimpleNamespace(node_name='rpm_imu_ekf', node_namespace='/', endpoint_gid=b'rpm')
        node.get_publishers_info_by_topic.return_value = [ekf]
        info = {'publisher_gid': {'data': b'rpm'}}

        def publish(sec, *, segment='rpm_imu_odom_1', child='base_link', speed=.40):
            namespace = types.SimpleNamespace
            header = namespace(stamp=namespace(sec=sec, nanosec=0), frame_id=segment)
            twist = namespace(linear=namespace(x=speed), angular=namespace(z=-.12))
            node.receive_rpm_imu_odometry(namespace(header=header, child_frame_id=child,
                                                     twist=namespace(twist=twist)), info)

        with patch('time.monotonic', return_value=10.) as steady:
            publish(101)  # Future or malformed messages never become a valid speed.
            publish(99, speed=float('nan'))
            publish(99, child='odom')
            self.assertIsNone(self.dispatch('/live/status', 'GET')['rpm_imu_velocity'])
            publish(99)
            publish(98, speed=.10)  # Ignore delayed samples from the same EKF segment.
            response = self.dispatch('/live/status', 'GET')
            self.assertIsNone(response['velocity'])
            self.assertIsNone(response['pose'])
            observed = response['rpm_imu_velocity']
            self.assertEqual(observed, dict(linear_mps=.40, angular_rps=-.12, frame='base_link', stamp=99.,
                                           stream_id='72706d:rpm_imu_odom_1', age_s=1., remaining_s=1.5, stale=False))

            node.count_publishers = lambda name: int(name == '/localization')
            self.assertEqual(self.dispatch('/live/status', 'GET')['rpm_imu_velocity'], observed)
            steady.return_value += 1.5  # Account for delivery delay even if ROS time has not advanced.
            self.assertIsNone(self.dispatch('/live/status', 'GET')['rpm_imu_velocity'])
            publish(100, segment='rpm_imu_odom_2', speed=0.)
            current = self.dispatch('/live/status', 'GET')['rpm_imu_velocity']
            self.assertNotEqual(current['stream_id'], observed['stream_id'])
            self.assertEqual(current['linear_mps'], 0.)
            for endpoints in ([], [ekf, ekf], [types.SimpleNamespace(**{**vars(ekf), 'endpoint_gid': b'new'})]):
                node.get_publishers_info_by_topic.return_value = endpoints
                self.assertIsNone(self.dispatch('/live/status', 'GET')['rpm_imu_velocity'])

    def test_camera_delivery_delay_monotonic_expiry_and_writer_changes(self):
        from test_realsense import report
        self.prepare_live()
        node = self.node
        node.settings['realsense_diagnostics_topic'] = '/diagnostics'
        camera = types.SimpleNamespace(node_namespace='/camera', node_name='camera', endpoint_gid=b'camera')
        node.get_publishers_info_by_topic.return_value = [camera]
        clock = node.get_clock().now()
        info = {'publisher_gid': {'data': b'camera'}}

        def publish(stamp):
            node.receive_realsense(report(stamp, stamp * 90, stamp * 400), info)

        def read(at=100):
            clock.nanoseconds = at * 1_000_000_000
            return self.dispatch('/live/status', 'GET')['realsense']

        with patch('time.monotonic', return_value=10.) as steady:
            publish(101)
            self.assertIsNone(read(101))  # Future reports cannot become current later.
            clock.nanoseconds = 100_000_000_000
            publish(80)
            self.assertEqual(read()['remaining_s'], 0.)
            publish(99)
            self.assertEqual(read()['remaining_s'], 1.5)
            self.assertIsNone(read()['streams'][0]['received_hz'])
            publish(98)
            self.assertEqual(read()['remaining_s'], 1.5)
            node.get_publishers_info_by_topic.return_value = [camera, camera]
            self.assertEqual(read()['remaining_s'], 0.)
            node.get_publishers_info_by_topic.return_value = [camera]
            steady.return_value += .25
            self.assertEqual(read()['remaining_s'], 1.25)
            self.assertEqual(read(98)['remaining_s'], 0.)
            self.assertEqual(read(102)['remaining_s'], 0.)
            steady.return_value += 1.25
            self.assertEqual(read()['remaining_s'], 0.)
            publish(99)
            self.assertEqual(read()['remaining_s'], 0.)

    def test_status_reads_finish_while_parameter_service_and_other_mutations_wait(self):
        self.prepare_live()
        service_requested = threading.Event()
        mutation_started = threading.Event()
        response = Future()

        def list_parameters(*args, **kwargs):
            service_requested.set()
            return response

        self.node.client = Mock(return_value=Mock(call=list_parameters))
        self.node.wait = self.bridge.BridgeNode.wait.__get__(self.node)
        self.node.configure_teleop = Mock(return_value={'applied': True})

        def configure():
            mutation_started.set()
            return self.dispatch('/teleop/configure', 'POST', {'enabled': True})

        with ThreadPoolExecutor(max_workers=3) as workers:
            query = workers.submit(self.dispatch, '/live/parameters', 'POST', {'node': '/atd_joy'})
            try:
                self.assertTrue(service_requested.wait(1))
                mutation = workers.submit(configure)
                self.assertTrue(mutation_started.wait(1))
                for route, key in (('/live/status', 'auto_drive'), ('/vehicle/status', 'ready')):
                    self.assertIn(key, workers.submit(self.dispatch, route, 'GET').result(timeout=1))
                self.node.configure_teleop.assert_not_called()
            finally:
                if not response.done():
                    response.set_result(types.SimpleNamespace(result=types.SimpleNamespace(names=[])))
            self.assertEqual(query.result()['items'], [])
            self.assertTrue(mutation.result()['applied'])

    def test_live_line_revision_rollback_and_session_guard(self):
        node = self.node
        node.settings = {'drive_tuning': True}
        state = dict(drive_session='drive', line='centerline', live_line='')
        node.parameters = lambda _, names: dict(items=[dict(name=n, value=state[n]) for n in names])
        def atomic(service, parameters):
            self.assertEqual(service, 'set_parameters_atomically')
            state.update(parameters)
            return types.SimpleNamespace(result=types.SimpleNamespace(successful=True))
        node.client = lambda _: types.SimpleNamespace(call=atomic)
        parameter = lambda name, value: types.SimpleNamespace(to_parameter_msg=lambda: (name, value))
        def post(**body):
            return self.dispatch('/live/line', 'POST', body)
        request = dict(action='apply', expected='', previous_line='centerline', session='drive', map_id='course',
                       map_sha256='a', hdmap_sha256='b', kind='custom', line='custom', overlay={'lines': {}})
        with patch.object(self.bridge, 'Parameter', parameter):
            result = post(**request)
            self.assertEqual(result['line'], 'custom')
            self.assertTrue(result['can_rollback'])
            self.assertEqual(result['experiment']['line'], 'custom')
            self.assertEqual(result['experiment']['action'], 'apply')
            self.assertEqual(post(action='read')['experiment'], result['experiment'])
            with self.assertRaises(ValueError):
                post(**request)
            old = post(**dict(request, action='rollback', expected=result['revision'], previous_line='custom'))
            self.assertIsNone(old['overlay'])
            self.assertEqual(old['experiment']['previous'], result['revision'])
            self.assertEqual(old['experiment']['action'], 'rollback')
            self.assertEqual(old['experiment']['line'], 'centerline')
            self.assertEqual(old['line'], 'centerline')
            self.assertNotEqual(old['revision'], result['revision'])
            state['drive_session'] = 'another'
            self.assertFalse(post(action='read')['can_rollback'])

    def test_live_auto_history_requires_one_matching_driver_and_fresh_payload(self):
        node = self.node
        endpoint = self.prepare_live()
        info = {'publisher_gid': {'data': b'writer'}}
        data = dict(state='propo', active=False, braking=False, reason='', map_id='map', line='centerline',
                    max_speed_mps=.5, launch_speed_cap_mps=10., session_id='driver', stamp_ns=100_000_000_000)
        limit = dict(planned_mps=.8, cap_mps=.5, target_limited=True, forward_output_limited=False)
        data['speed'] = dict(stamp_ns=data['stamp_ns'], tracking_session_id='loc', epoch=1,
                             validity_s=.25, estimated_mps=.4, target_mps=.5, limit=limit)
        msg = types.SimpleNamespace(data=json.dumps(data))
        read = lambda: node.dispatch('/live/status', 'GET', {})['auto_drive']
        with patch.object(self.bridge.time, 'time_ns', return_value=data['stamp_ns']), \
                patch.object(self.bridge.time, 'monotonic_ns', return_value=100):
            node.receive_auto_drive(msg, info)
            self.assertEqual(read()['current']['state'], 'propo')
            self.assertEqual(read()['current']['launch_speed_cap_mps'], 10.)
            self.assertEqual(read()['current']['speed']['limit'], limit)
            node.get_publishers_info_by_topic.return_value = [endpoint, endpoint]
            self.assertEqual((read()['publishers'], read()['current']), (2, None))
            node.get_publishers_info_by_topic.return_value = [endpoint]
            self.assertFalse(read()['history'])
            endpoint.node_name = 'rosbag2_player'
            node.receive_auto_drive(msg, info)
            self.assertIsNone(read()['current'])
            endpoint.node_name = 'atd_auto_drive'
            node.receive_auto_drive(msg, {'publisher_gid': {'data': b'old'}})
            self.assertIsNone(read()['current'])
            node.receive_auto_drive(msg, info)
            node.receive_auto_drive(types.SimpleNamespace(data='{'), info)
            self.assertIsNone(read()['current'])
            node.get_publishers_info_by_topic.return_value = []
            self.assertEqual(read()['publishers'], 0)

    def status(self, **values):
        self.node.cache.put('teleop_status', {
            'configuring': True, 'profile_valid': True, 'ready': False,
            'profile_path': str(self.node.teleop_profiles.path), 'profile': self.profile, **values})

    def save(self):
        self.status()
        self.node.teleop_profiles.write(self.profile, self.node.teleop_profiles.read()['revision'],
                                       self.node.cache.teleop_status())

    def test_profile_can_be_read_without_running_node_but_cannot_be_saved(self):
        result = self.dispatch('/teleop/profile', 'GET')
        self.assertFalse(result['saved'])
        self.assertFalse(result['applied'])
        with self.assertRaises(ValueError):
            self.dispatch('/teleop/profile', 'PUT', {'profile': self.profile, 'revision': result['revision']})

    def test_reload_is_single_request_and_never_resumes_output(self):
        self.save()
        result = self.dispatch('/teleop/reload', 'POST')
        self.assertFalse(result['output_resumed'])
        self.clients['reload'].call_async.assert_called_once()
        self.clients['configure'].call_async.assert_not_called()
        self.assertIsNone(self.node.cache.teleop_status()['status'])

    def test_resume_requires_saved_mapping_to_match_active_mapping(self):
        self.save()
        active = self.node.teleop_profiles.read()['profile']
        active['axes']['steering']['axis'] = 'right_x'
        self.status(profile=active)
        with self.assertRaises(ValueError):
            self.dispatch('/teleop/configure', 'POST', {'enabled': False})
        self.clients['configure'].call_async.assert_not_called()
        self.status()
        result = self.dispatch('/teleop/configure', 'POST', {'enabled': False})
        self.assertTrue(result['output_resumed'])
        self.assertIs(self.clients['configure'].call_async.call_args.args[0].data, False)

    def test_missing_status_and_non_boolean_config_request_are_rejected(self):
        with self.assertRaises(ValueError):
            self.dispatch('/teleop/configure', 'POST', {'enabled': True})
        self.status()
        with self.assertRaises(ValueError):
            self.dispatch('/teleop/configure', 'POST', {'enabled': 1})
        self.clients['configure'].call_async.assert_not_called()

    def test_event_only_profile_can_resume_but_empty_or_enable_only_cannot(self):
        from atd_teleop_tools import profile as profiles
        for role in ('record_start', 'record_stop', 'vgl_trigger'):
            with self.subTest(role=role):
                self.profile = profiles.default_profile()
                self.profile['buttons'][role] = 'cross'
                self.save()
                self.status(ready=False, events_ready=False)
                result = self.dispatch('/teleop/configure', 'POST', {'enabled': False})
                self.assertTrue(result['output_resumed'])
        calls = self.clients['configure'].call_async.call_count
        for enable in ('', 'r1'):
            with self.subTest(enable=enable):
                self.profile = profiles.default_profile()
                self.profile['buttons']['enable'] = enable
                self.save()
                self.status()
                with self.assertRaisesRegex(ValueError, '割り当て'):
                    self.dispatch('/teleop/configure', 'POST', {'enabled': False})
        self.assertEqual(self.clients['configure'].call_async.call_count, calls)

    def test_timeout_invalidates_observation_and_does_not_retry(self):
        self.save()
        self.node.wait = Mock(side_effect=ValueError('ROS service timeout'))
        with self.assertRaisesRegex(ValueError, 'timeout'):
            self.dispatch('/teleop/reload', 'POST')
        self.clients['reload'].call_async.assert_called_once()
        self.assertIsNone(self.node.cache.teleop_status()['status'])

    def test_unknown_or_drive_route_is_not_forwarded(self):
        for path in ('/teleop/drive', '/teleop/command', '/unknown'):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, 'Unsupported'):
                self.dispatch(path, 'POST', {'throttle': 1})

    def test_mutations_bind_to_the_observed_bridge_instance(self):
        self.save()
        current = self.dispatch('/teleop/profile', 'GET')
        old_revision = current['revision']
        self.node.identity['instance_id'] = 'replacement_bridge'
        # Identical saved settings (and hence revision) do not identify a Jetson.
        self.assertEqual(self.node.teleop_profiles.read()['revision'], old_revision)
        for identity in ({}, {'instance_id': 'test_bridge'}, {'instance_id': 1}):
            for path, method, body in (
                    ('/teleop/configure', 'POST', {'enabled': True}),
                    ('/teleop/reload', 'POST', {}),
                    ('/teleop/profile', 'PUT', {'profile': self.profile, 'revision': old_revision})):
                with self.subTest(identity=identity, path=path), self.assertRaisesRegex(ValueError, '接続先'):
                    self.node.dispatch(path, method, {**body, **identity})
        self.clients['configure'].call_async.assert_not_called()
        self.clients['reload'].call_async.assert_not_called()


class ManualMonitorTests(unittest.TestCase):
    def setUp(self):
        bridge = load_bridge_module()
        self.node = object.__new__(bridge.BridgeNode)
        self.node.identity = {'environment': 'jetson', 'instance_id': 'test_bridge'}
        self.node.cache = Cache()
        self.node.operation_lock = threading.RLock()
        self.node.observation_lock = threading.Lock()
        self.node.settings = dict(teleop_node='/atd_teleop_node', teleop_command_topic='/teleop/command',
                                  joy_drive_status_topic='/vehicle/joy_drive/status', pico_status_topic='/vehicle/pico/status')
        self.info = {'publisher_gid': {'data': b'writer'}}
        self.endpoints = {
            topic: [types.SimpleNamespace(node_namespace='/', node_name=name, endpoint_gid=list(b'writer'))]
            for topic, name in [('/teleop/command', 'atd_teleop_node'), ('/vehicle/joy_drive/status', 'atd_joy_drive'),
                                ('/vehicle/pico/status', 'atd_vehicle_interface')]}
        self.node.get_publishers_info_by_topic = self.endpoints.__getitem__
        stamp = types.SimpleNamespace(sec=100, nanosec=0)
        self.joy = types.SimpleNamespace(header=types.SimpleNamespace(frame_id='atd_gamepad', stamp=stamp),
            source='joy', valid=True, steering=-.4, throttle=0., enable_requested=False)
        self.status = types.SimpleNamespace(header=types.SimpleNamespace(frame_id='pico', stamp=stamp),
            has_report=True, serial='abc', session_id='link', sequence_number=1, selector=1, rx_mode_us=1900,
            active_path=2, fault_bits=0, servo_us=1400, esc_us=1750, joy_active=True, reason='')
        self.bridge = bridge

    def query(self, now=100.01):
        with patch.object(self.bridge.time, 'time', return_value=now):
            return self.node.dispatch('/input/status', 'GET', {})['drive_monitor']

    def publish(self):
        self.node.cache.put('manual_joy', self.bridge.joy_sample(self.joy, self.info))
        self.bridge.receive_feedback(self.node.cache, self.status, self.info)

    def test_same_report_can_revoke_attribution_but_cannot_refresh_pwm(self):
        self.publish()
        data = self.query()
        self.assertEqual((data['joy']['steering'], data['joy']['throttle']), (-.4, 0.))
        self.assertEqual((data['board']['ch3'], data['board']['control_source']), ('jetson', 'dualsense'))
        self.assertEqual((data['board']['servo_us'], data['board']['esc_us']), (1400, 1750))
        self.status.joy_active = False
        self.publish()
        self.assertEqual(self.query()['board']['control_source'], 'host')
        self.assertIsNone(self.query(100.16)['board'])
        self.assertIsNotNone(self.query(100.16)['joy'])
        self.assertIsNone(self.query(100.26)['joy'])

    def test_ch3_switch_and_output_path_are_separate(self):
        for path, pulse, route, position in [(1, 1900, 'propo', 'jetson'), (0, 1700, 'standby', 'jetson'),
                                             (0, 1550, 'standby', 'middle'), (1, 1300, 'propo', 'propo'),
                                             (0, 0, 'standby', 'unknown'), (2, 0, 'dualsense', 'unknown')]:
            with self.subTest(path=path, pulse=pulse):
                self.status.active_path, self.status.rx_mode_us = path, pulse
                self.publish()
                board = self.query()['board']
                self.assertEqual((board['ch3'], board['control_source']), (position, route))
                self.assertEqual(board['rx_mode_us'], pulse or None)
        self.status.active_path, self.status.fault_bits = 3, 1
        self.publish()
        board = self.query()['board']
        self.assertEqual((board['control_source'], board['pwm_enabled'], board['esc_us']), ('fault', False, None))

    def test_missing_publishers_invalid_input_and_usb_disconnect_clear_values_independently(self):
        self.publish()
        self.endpoints['/teleop/command'][0].node_name = 'rosbag2_player'
        self.assertIsNone(self.query()['joy'])
        self.assertIsNotNone(self.query()['board'])
        self.endpoints['/teleop/command'][0].node_name = 'atd_teleop_node'
        self.joy.valid = False
        self.publish()
        self.assertIsNone(self.query()['joy'])
        self.endpoints['/vehicle/joy_drive/status'][0].endpoint_gid = list(b'restarted')
        self.assertIsNone(self.query()['board'])
        self.endpoints['/vehicle/joy_drive/status'][0].endpoint_gid = list(b'writer')
        self.status.has_report, self.status.reason = False, 'Pico 切断'
        self.publish()
        self.assertEqual(self.query()['board_reason'], 'Pico 切断')
        self.assertIsNone(self.query()['board'])

    def test_monitor_only_uses_cdc1_without_inventing_ch3_position_or_output_pulses(self):
        self.status.has_report = False
        self.publish()
        telemetry = dict(stamp=100., age_s=.01, stale=False, serial='ABC', instance_id='usb', rc_valid=True,
                         sbus_fresh=True, sbus_flags=0, channels=[992]*16, active_path=1, fault_bits=0)
        status = dict(connected=True, streaming=True, serial='ABC', instance_id='usb', telemetry=telemetry)
        def send():
            self.node.pico_status(types.SimpleNamespace(data=json.dumps(status)), self.info)
        send()
        board = self.query()['board']
        self.assertEqual((board['source'], board['authority_channel'], board['ch3_raw'], board['control_source']),
                         ('cdc1', None, None, 'propo'))
        self.assertEqual((board['ch3'], board['rx_mode_us'], board['servo_us'], board['esc_us']), ('unknown', None, None, None))
        telemetry['channels'][2], telemetry['channels'][4] = 172, 1811
        status['authority_channel'] = 5
        send()
        self.assertEqual((self.query()['board']['authority_channel'], self.query()['board']['ch3_raw']), (5, 1811))
        telemetry['instance_id'] = 'old-connection'
        send()
        self.assertIsNone(self.query()['board'])
        telemetry['instance_id'] = 'usb'
        telemetry['authority_channel'] = 3
        send()
        self.assertIsNone(self.query()['board']['ch3_raw'])
        telemetry['authority_channel'] = 5
        telemetry['active_path'] = 2
        send()
        self.assertEqual(self.query()['board']['control_source'], 'host')
        self.assertIsNone(self.query(100.4)['board'])
        status['serial'] = telemetry['serial'] = 'different'
        send()
        self.assertIsNone(self.query()['board'])

    def test_missing_cdc0_does_not_restore_older_cdc1_route(self):
        def receiver(stamp):
            telemetry = dict(stamp=stamp, age_s=0., stale=False, serial='ABC', instance_id='usb', rc_valid=True,
                             sbus_fresh=True, sbus_flags=0, channels=[992]*16, active_path=1, fault_bits=0)
            status = dict(connected=True, streaming=True, serial='ABC', instance_id='usb', telemetry=telemetry)
            self.node.pico_status(types.SimpleNamespace(data=json.dumps(status)), self.info)

        receiver(99.98)
        self.publish()  # CDC0 DualSense @ 100.0
        self.assertEqual(self.query()['board']['control_source'], 'dualsense')
        self.assertIsNone(self.query(100.16)['board'])
        self.status.has_report = False
        self.status.header.stamp = types.SimpleNamespace(sec=0, nanosec=0)
        self.publish()
        self.assertIsNone(self.query(100.16)['board'])
        self.endpoints['/vehicle/joy_drive/status'].clear()
        self.assertIsNone(self.query(100.16)['board'])
        receiver(100.14)
        self.assertEqual(self.query(100.16)['board']['control_source'], 'propo')

    def test_calibration_snapshot_requires_fresh_manual_input_and_output_from_the_same_board(self):
        self.status.active_path, self.status.esc_us = 1, 1500
        self.publish()
        telemetry = dict(stamp=99.97, age_s=.01, stale=False, serial='ABC', instance_id='usb', rc_valid=True,
                         sbus_fresh=True, sbus_flags=0, channels=[992, 1003]+[992]*14, active_path=1, fault_bits=0)
        status = dict(connected=True, streaming=True, serial='ABC', instance_id='usb', telemetry=telemetry)

        def query():
            self.node.pico_status(types.SimpleNamespace(data=json.dumps(status)), self.info)
            with patch.object(self.bridge.time, 'time', return_value=100.01):
                return self.node.dispatch('/vehicle/auto-calibration-input', 'GET', {})['sample']

        self.assertEqual(query(), dict(ch2_raw=1003, esc_us=1500, servo_us=1400, serial='abc', skew_ms=30))
        for change in (dict(stamp=99.91), dict(rc_valid=False), dict(active_path=2), dict(fault_bits=1)):
            before = telemetry.copy()
            telemetry.update(change)
            self.assertIsNone(query())
            telemetry.update(before)
        status['serial'] = telemetry['serial'] = 'different'
        self.assertIsNone(query())
        status['serial'] = telemetry['serial'] = 'ABC'
        self.status.has_report = False
        self.publish()
        self.assertIsNone(query())


if __name__ == '__main__':
    unittest.main()
