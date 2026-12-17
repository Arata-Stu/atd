"""Jetson-local HTTP observations and bounded ROS configuration requests."""
from __future__ import annotations

import json
import math
import os
import re
import socket
import sys
import threading
import time
import uuid
from collections import Counter, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml
from atd_teleop_tools import profile as teleop_profiles
from atd_localization.observation_node import ObservationNode

from .auto_drive import AutoDriveWindow
from .localization import live_observations, observation
from .planning import live_plan, observation as planning_observation
from .control import live_control, observation as control_observation
from .speed_control import SpeedWindow
from .rpm_calibration import RpmCalibration
from .gyro_calibration import GyroMonitor
from .realsense import ingress_sample, remaining_s as ingress_remaining_s
from .jetson_overview import JetsonLoadWindow, recent_joy, recent_recording
from . import ftg_tuning
from .ftg_preview import FtgEvents, live_preview, observation as ftg_observation
from .drive_monitor import (
    CDC0_TIMEOUT_S, CDC1_DEFAULT_TIMEOUT_S, calibration_input, drive_monitor,
    joy_sample, publisher_gid, receive_feedback,
)
from .gazebo import GazeboDriveWindow, ground_truth_sample, live_gazebo_sample, vehicle_hold_sample
from .core import Cache, ProfileStore, TeleopProfileStore, PropoProfileStore, VehicleProfileStore, prepare_parameter_value


OBSERVATION_PATHS = frozenset((
    '/live/status', '/input/status', '/teleop/status', '/propo/status', '/vehicle/status',
    '/vehicle/auto-calibration-input', '/recording/status', '/camera/calibration', '/camera/gyro',
))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def pose_value(pose, header):
    q = pose.orientation
    return {'x': pose.position.x, 'y': pose.position.y, 'z': pose.position.z,
            'yaw': math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)),
            'frame': header.frame_id, 'stamp': stamp(header)}


def velocity_value(twist, header):
    return {'linear_mps': twist.linear.x, 'angular_rps': twist.angular.z,
            'linear': {'x': twist.linear.x, 'y': twist.linear.y, 'z': twist.linear.z},
            'frame': header.frame_id, 'stamp': stamp(header)}


def parameter_value(value):
    fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value',
              5: 'byte_array_value', 6: 'bool_array_value', 7: 'integer_array_value',
              8: 'double_array_value', 9: 'string_array_value'}
    if value.type not in fields:
        return None
    result = getattr(value, fields[value.type])
    if value.type == 5:
        return [v[0] if isinstance(v, bytes) else int(v) for v in result]
    return list(result) if value.type >= 5 else result


def parameter_message(name, value, item):
    value = prepare_parameter_value(value, item)
    if item['type'] >= 5:
        # Inferring an empty list always gives BYTE_ARRAY in rclpy.
        candidate = Parameter(name, Parameter.Type(item['type']), value)
    else:
        candidate = Parameter(name, value=value)
    if candidate.type_.value != item['type']:
        raise ValueError('Parameter type mismatch: ' + name)
    return candidate.to_parameter_msg()


class ParameterServices:
    def __init__(self, observer, node_name):
        from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParametersAtomically

        self.clients = {}
        for name, service in (
            ('list_parameters', ListParameters), ('describe_parameters', DescribeParameters),
            ('get_parameters', GetParameters), ('set_parameters_atomically', SetParametersAtomically),
        ):
            self.clients[name] = observer.create_client(service, node_name + '/' + name)

    def wait_for_services(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        return all(client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic()))
                   for client in self.clients.values())

    def call(self, name, **fields):
        client = self.clients[name]
        return client.call_async(client.srv_type.Request(**fields))


class BridgeNode(ObservationNode):
    def __init__(self):
        from atd_interfaces.msg import ControlStatus, DriveCommand, JoyDriveStatus, LocalizationStatus, PlanningStatus, SpeedControlStatus
        from atd_interfaces.srv import PicoSettings, SetSpeedTable
        from atd_esc_trials.store import TrialStore
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        super().__init__('atd_web_bridge', ros_args=sys.argv[1:])
        defaults = {'port': 8790, 'environment': 'jetson', 'freshness_s': 2.5, 'esc_trials_enabled': False,
            'gazebo_control_topic': '/atd/gazebo/control_state',
            'gazebo_hold_topic': '/atd/gazebo/vehicle_hold',
            'gazebo_gt_topic': '/atd/gazebo/aligned_ground_truth', 'gazebo_gt_stream_id': '',
            'localization_topic': '/localization/status',
            'planning_topic': '/planning/status',
            'control_topic': '/control/status',
            'speed_control_topic': '/control/speed_status',
            'auto_drive_topic': '/vehicle/auto_drive/status',
            'ftg_decision_topic': '/depth_ftg/status',
            'ftg_drive_topic': '/atd_ftg_drive/status',
            'ftg_preview_topic': '/depth_ftg/preview',
            'odometry_topic': '/localization/odometry', 'pose_topic': '/localization/pose',
            'rpm_imu_odometry_topic': '/localization/rpm_imu/odom',
            'velocity_topic': '/vehicle/velocity', 'joy_topic': '/joy',
            'joy_raw_topic': '/joy/raw', 'joy_status_topic': '/joy/status',
            'joy_node': '/atd_joy_node', 'profile_path': '/data/results/runs/input/dualsense.yaml',
            'teleop_node': '/atd_teleop_node', 'teleop_status_topic': '/teleop/status',
            'teleop_command_topic': '/teleop/command', 'joy_drive_status_topic': '/vehicle/joy_drive/status',
            'teleop_profile_path': '/data/results/runs/input/teleop.yaml',
            'pico_status_topic': '/vehicle/pico/status', 'rc_status_topic': '/rc/status',
            'rc_node': '/atd_rc_input_node', 'rc_profile_path': '/data/results/runs/input/propo.yaml',
            'vehicle_status_topic': '/vehicle/layout/status',
            'vehicle_profile_path': '/data/results/runs/vehicle/layout.yaml',
            'auto_calibration_path': '/data/results/runs/vehicle/auto_drive.yaml',
            'feedforward_path': '/data/results/runs/vehicle/throttle_feedforward.json',
            'camera_gyro_topic': '/camera/camera/gyro/sample', 'camera_imu_topic': '/camera/camera/imu',
            'camera_calibration_topic': '/camera/calibration/preview',
            'recording_status_topic': '/recording/status',
            'realsense_diagnostics_topic': '/diagnostics',
            'jetson_diagnostics_topic': '/system/jetson/diagnostics',
            'parameter_node_prefix': '/atd_', 'parameter_allowlist_json': '{}', 'drive_tuning': False, 'ftg_tuning': False}
        self.settings = {key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
                         for key, value in defaults.items()}
        if not 1024 <= self.settings['port'] <= 65535 or not .1 <= self.settings['freshness_s'] <= 30:
            raise ValueError('Invalid bridge port or freshness_s')
        self.allowed = json.loads(self.settings['parameter_allowlist_json'])
        if not isinstance(self.allowed, dict) or any(not isinstance(k, str) or not isinstance(v, list)
                or any(not isinstance(name, str) for name in v) for k, v in self.allowed.items()):
            raise ValueError('parameter_allowlist_json must map nodes to parameter-name lists')
        self.cache = Cache(self.settings['freshness_s'])
        environment = self.settings['environment']
        if environment not in ('jetson', 'gazebo') or environment == 'gazebo' and not self.get_parameter('use_sim_time').value:
            raise ValueError('Gazebo 接続にはシミュレーション時計が必要です。environment は jetson / gazebo で指定してください')
        self.allowed.pop(ftg_tuning.NODE, None)
        if environment == 'jetson':
            if self.settings['ftg_tuning']:
                self.allowed[ftg_tuning.NODE] = ['ftg_tuning', 'ftg_compare']
            if self.settings['drive_tuning']:
                from atd_control.drive_tuning import DEFAULT_DRIVE_TUNING
                self.allowed['/atd_auto_drive'] = list(DEFAULT_DRIVE_TUNING.values())
            else:
                self.allowed.pop('/atd_auto_drive', None)
        self.operation_lock = threading.RLock()
        self.observation_lock = threading.Lock()
        self.identity = {'schema': 'atd.web_bridge.v1', 'instance_id': uuid.uuid4().hex,
                         'environment': environment,
                         'hostname': socket.gethostname(), 'node': self.get_fully_qualified_name(), 'pid': os.getpid()}
        self.parameter_clients = {}
        self.subscriptions_ = []
        self.subscribe(LocalizationStatus, 'localization_topic',
                       lambda m: self.cache.put('localization', observation(m)))
        self.subscribe(PlanningStatus, 'planning_topic',
                       lambda m: self.cache.put('planning', planning_observation(m)))
        self.subscribe(ControlStatus, 'control_topic', lambda m, info: self.cache.put(
            'control', dict(control_observation(m), publisher_gid=publisher_gid(info))))
        if environment == 'gazebo':
            self.gazebo_window = GazeboDriveWindow(self.settings['freshness_s'])
            self.subscribe(String, 'gazebo_control_topic', self.receive_gazebo)
            self.subscribe(String, 'gazebo_hold_topic', self.receive_gazebo_hold)
            if self.settings['gazebo_gt_stream_id']:
                self.subscribe(String, 'gazebo_gt_topic', self.receive_gazebo_gt)
            return
        self.speed_window = SpeedWindow(self.cache)
        self.auto_drive = AutoDriveWindow()
        self.jetson_load = JetsonLoadWindow(self.cache.fresh_s)
        self.esc_trials = TrialStore()
        self.profiles = ProfileStore(self.settings['profile_path'])
        self.teleop_profiles = TeleopProfileStore(self.settings['teleop_profile_path'])
        self.propo_profiles = PropoProfileStore(self.settings['rc_profile_path'])
        self.vehicle_profiles = VehicleProfileStore(self.settings['vehicle_profile_path'])
        self.rpm_calibration = RpmCalibration()
        self.gyro_monitor = GyroMonitor(self)
        self.create_timer(.25, self.gyro_monitor.update)
        self.subscribe(SpeedControlStatus, 'speed_control_topic', self.speed_window.receive)
        self.subscribe(String, 'auto_drive_topic', self.receive_auto_drive, 10)
        self.pico_settings_client = self.create_client(PicoSettings, '/vehicle/pico/settings')
        self.speed_table_client = self.create_client(SetSpeedTable, '/control/set_speed_table')
        self.subscribe(Odometry, 'odometry_topic', self.odometry)
        self.subscribe(Odometry, 'rpm_imu_odometry_topic', self.receive_rpm_imu_odometry)
        self.subscribe(PoseStamped, 'pose_topic', lambda m: self.cache.put('pose', pose_value(m.pose, m.header)))
        self.subscribe(TwistStamped, 'velocity_topic', lambda m: self.cache.put('velocity', velocity_value(m.twist, m.header)))
        self.subscribe(Joy, 'joy_topic', lambda m: self.joy('normalized', m))
        self.subscribe(Joy, 'joy_raw_topic', lambda m: self.joy('raw', m))
        self.subscribe(String, 'joy_status_topic', self.status)
        self.subscribe(String, 'teleop_status_topic', self.teleop_status)
        from diagnostic_msgs.msg import DiagnosticArray
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscribe(DiagnosticArray, 'realsense_diagnostics_topic', self.receive_realsense, latest)
        self.subscribe(String, 'camera_calibration_topic', self.calibration_frame, latest)
        self.ftg_events = FtgEvents()
        self.subscribe(String, 'ftg_preview_topic', self.receive_ftg_preview, latest)
        if self.identity['environment'] == 'jetson':
            self.subscribe(String, 'ftg_decision_topic',
                           lambda m, info: self.ftg_events.decision(m.data, publisher_gid(info)), latest)
            self.subscribe(String, 'ftg_drive_topic', self.receive_ftg_drive, latest)
            self.subscribe(DiagnosticArray, 'jetson_diagnostics_topic', self.receive_jetson_load, latest)
        self.subscribe(DriveCommand, 'teleop_command_topic',
                       lambda m, info: self.cache.put('manual_joy', joy_sample(m, info)), latest)
        self.subscribe(JoyDriveStatus, 'joy_drive_status_topic',
                       lambda m, info: receive_feedback(self.cache, m, info), latest)
        self.subscribe(String, 'pico_status_topic', self.pico_status)
        # 入力画面の閲覧中だけ、状態配信 (10 Hz) の間の Pico サンプルも保持する。
        self.rc_until = 0.
        self.rc_sub = None
        self.rc_source = None
        self.rc_rows = deque(maxlen=128)
        self.rc_lock = threading.Lock()
        self.create_timer(.25, self.rc_monitor)
        self.subscribe(String, 'rc_status_topic', self.rc_status)
        self.subscribe(String, 'vehicle_status_topic', self.vehicle_status)
        self.subscribe(String, 'recording_status_topic', self.recording_status)
        self.joy_clients = {
            'configure': self.create_client(SetBool, self.settings['joy_node'] + '/configure'),
            'reload': self.create_client(Trigger, self.settings['joy_node'] + '/reload_profile')}
        self.teleop_clients = {
            'configure': self.create_client(SetBool, self.settings['teleop_node'] + '/configure'),
            'reload': self.create_client(Trigger, self.settings['teleop_node'] + '/reload_profile')}
        self.propo_clients = {
            'configure': self.create_client(SetBool, self.settings['rc_node'] + '/configure'),
            'reload': self.create_client(Trigger, self.settings['rc_node'] + '/reload_profile')}

    def subscribe(self, kind, setting, callback, qos=qos_profile_sensor_data):
        self.subscriptions_.append(self.create_subscription(kind, self.settings[setting], callback, qos))

    def odometry(self, message):
        self.cache.put('pose', pose_value(message.pose.pose, message.header))
        velocity = velocity_value(message.twist.twist, message.header)
        velocity['frame'] = message.child_frame_id
        self.cache.put('velocity', velocity)

    def receive_rpm_imu_odometry(self, message, info):
        gid = publisher_gid(info)
        observed = stamp(message.header)
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        twist = message.twist.twist
        if (not gid or message.child_frame_id != 'base_link' or not message.header.frame_id
                or not 0 < observed <= ros_now or not math.isfinite(twist.linear.x)
                or not math.isfinite(twist.angular.z)):
            return
        # EKF resets change the odometry frame without changing the DDS publisher.
        stream_id = f'{gid}:{message.header.frame_id}'
        previous = self.cache.get('rpm_imu_velocity')
        if previous and previous['stream_id'] == stream_id and previous['stamp'] >= observed:
            return
        self.cache.put('rpm_imu_velocity', dict(linear_mps=twist.linear.x, angular_rps=twist.angular.z,
                       frame=message.child_frame_id, stamp=observed, stream_id=stream_id,
                       publisher_gid=gid, arrival_age_s=ros_now - observed))

    def rpm_imu_velocity(self, ros_now):
        sample = self.cache.get('rpm_imu_velocity')
        if not sample or sample['stale']:
            return None
        if sample.pop('publisher_gid') != self.observation_gid('rpm_imu_odometry_topic', '/rpm_imu_ekf'):
            return None
        stamp_age = ros_now - sample['stamp']
        age = max(stamp_age, sample.pop('arrival_age_s') + sample['age_s'])
        if stamp_age < 0 or age >= self.cache.fresh_s:
            return None
        return dict(sample, age_s=age, remaining_s=self.cache.fresh_s - age)

    def joy(self, key, message):
        value = {'axes': list(message.axes), 'buttons': list(message.buttons),
                 'frame': message.header.frame_id, 'stamp': stamp(message.header)}
        if key == 'raw':
            try:
                value['generation'] = int(message.header.frame_id.rsplit('_', 1)[1])
            except (ValueError, IndexError):
                value['generation'] = None
        self.cache.put(key, value)

    def status(self, message, info):
        try:
            value = yaml.safe_load(message.data)
            if isinstance(value, dict) and type(value.get('configuring')) is bool:
                self.cache.put('status', dict(value, publisher_gid=publisher_gid(info)))
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid joy/status YAML')

    def teleop_status(self, message):
        try:
            value = yaml.safe_load(message.data)
            if isinstance(value, dict) and type(value.get('configuring')) is bool:
                self.cache.put('teleop_status', value)
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid teleop/status YAML')

    def rc_monitor(self):
        if time.monotonic() < self.rc_until:
            if self.rc_sub is None:
                from atd_interfaces.msg import PicoTelemetry
                self.rc_sub = self.create_subscription(
                    PicoTelemetry, '/vehicle/pico/telemetry', self.rc_sample, qos_profile_sensor_data)
        elif self.rc_sub is not None:
            self.destroy_subscription(self.rc_sub)
            self.rc_sub = None
            with self.rc_lock:
                self.rc_rows.clear()
                self.rc_source = None

    def rc_sample(self, msg):
        source = (msg.serial, msg.instance_id)
        valid = msg.rc_valid and msg.sbus_fresh and not (msg.sbus_flags & 12)
        with self.rc_lock:
            if source != self.rc_source or not valid:
                self.rc_rows.clear()
                self.rc_source = source
            if valid:
                self.rc_rows.append((msg.board_us, msg.sequence_number, msg.sbus_frames,
                                     int(msg.channels[0]), int(msg.channels[1])))

    def pico_status(self, message, info):
        try:
            if len(message.data) > 65536:
                raise ValueError('Pico status exceeds 64 KiB')
            value = yaml.safe_load(message.data)
            if isinstance(value, dict) and type(value.get('connected')) is bool and type(value.get('streaming')) is bool:
                value['publisher_gid'] = publisher_gid(info)
                self.cache.put('pico_status', value)
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid vehicle/pico/status YAML')

    def rc_status(self, message):
        try:
            if len(message.data) > 65536:
                raise ValueError('RC status exceeds 64 KiB')
            value = yaml.safe_load(message.data)
            if isinstance(value, dict) and type(value.get('configuring')) is bool:
                self.cache.put('rc_status', value)
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid rc/status YAML')

    def vehicle_status(self, message):
        try:
            if len(message.data) > 65536:
                raise ValueError('Vehicle status exceeds 64 KiB')
            value = yaml.safe_load(message.data)
            if not isinstance(value, dict) or type(value.get('profile_valid')) is not bool:
                raise ValueError('Invalid vehicle status')
            stamp = value.get('stamp')
            if type(stamp) not in (int, float) or not -1e12 <= stamp <= 1e12 or not math.isfinite(stamp):
                raise ValueError('Invalid vehicle status stamp')
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            value['source_age_s'] = max(0., age) if math.isfinite(age) and age >= -.05 else None
            self.cache.put('vehicle_layout_status', value)
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid vehicle/layout/status YAML')

    def calibration_frame(self, message):
        if len(message.data) > 1500000:
            return
        try:
            frame = json.loads(message.data)
            if isinstance(frame, dict):
                self.cache.put('calibration_frame', frame)
        except ValueError:
            return

    def recording_status(self, message):
        try:
            if len(message.data) > 65536:
                raise ValueError('Recording status exceeds 64 KiB')
            value = yaml.safe_load(message.data)
            if not isinstance(value, dict):
                raise ValueError('Invalid recording status')
            if type(value.get('schema_version')) is not int or value['schema_version'] != 1 \
                    or type(value.get('instance_id')) is not str or not value['instance_id'] \
                    or value.get('state') not in ('idle', 'starting', 'recording', 'stopping', 'error'):
                raise ValueError('Invalid recording status schema or state')
            stamp = value.get('stamp')
            if type(stamp) not in (int, float) or not 0 <= stamp <= 1e12 or not math.isfinite(stamp):
                raise ValueError('Invalid recording status stamp')
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            value['source_age_s'] = max(0., age) if math.isfinite(age) and age >= -.05 else None
            self.cache.put('recording_status', value)
        except (ValueError, yaml.YAMLError):
            self.get_logger().warning('Invalid recording/status YAML')

    def configure_propo(self, path, body):
        state = self.cache.propo_status()
        status = state.get('input')
        if not status or status['stale'] or not self.propo_profiles.matches_path(status):
            raise ValueError('プロポ node の新鮮な状態と profile_path の一致が必要です')
        reloading = path.endswith('/reload')
        if reloading:
            self.propo_profiles.require_configuring(state)
            if not self.propo_profiles.read()['saved']:
                raise ValueError('プロポの役割を保存してから再読込してください')
            request = Trigger.Request()
        else:
            if type(body.get('enabled')) is not bool:
                raise ValueError('enabled は bool で指定してください')
            if body['enabled'] is False:
                if not self.propo_profiles.read(state)['applied']:
                    raise ValueError('保存したプロポの役割を再読込してからイベント出力を再開してください')
                if not state.get('input_current') or not state.get('board') or not status.get('input_instance_id') \
                        or status['input_instance_id'] != state['board'].get('instance_id') \
                        or status.get('serial') != state['board'].get('serial'):
                    raise ValueError('同じ Pico からの新鮮で正常なプロポ入力が必要です')
            request = SetBool.Request(data=body['enabled'])
        client = self.propo_clients['reload' if reloading else 'configure']
        if not client.wait_for_service(timeout_sec=.5):
            raise ValueError('プロポ service 未接続。成功とは扱いません')
        try:
            result = self.wait(client.call_async(request))
            if not result.success:
                raise ValueError(result.message or 'プロポ node が操作を拒否しました')
            return {'applied': True, 'message': result.message,
                    'output_resumed': not reloading and body['enabled'] is False}
        finally:
            self.cache.invalidate('rc_status')

    def configure_teleop(self, path, body):
        state = self.cache.teleop_status()
        status = state.get('status')
        if not status or status['stale'] or not self.teleop_profiles.matches_path(status):
            raise ValueError('Teleop node の新鮮な状態と profile_path の一致が必要です')
        reloading = path.endswith('/reload')
        if reloading:
            self.teleop_profiles.require_configuring(state)
            if not self.teleop_profiles.read()['saved']:
                raise ValueError('操作割り当てを保存してから再読込してください')
            request = Trigger.Request()
        else:
            if type(body.get('enabled')) is not bool:
                raise ValueError('enabled は bool で指定してください')
            if body['enabled'] is False:
                profile_state = self.teleop_profiles.read(state)
                if not profile_state['applied']:
                    raise ValueError('保存した操作割り当てを再読込してから出力を再開してください')
                if not teleop_profiles.usable(profile_state['profile']):
                    raise ValueError('操舵とスロットル、または記録／VGL再照合ボタンを割り当ててください')
            request = SetBool.Request(data=body['enabled'])
        client = self.teleop_clients['reload' if reloading else 'configure']
        if not client.wait_for_service(timeout_sec=.5):
            raise ValueError('Teleop service 未接続。成功とは扱いません')
        try:
            result = self.wait(client.call_async(request))
            if not result.success:
                raise ValueError(result.message or 'Teleop node が操作を拒否しました')
            return {'applied': True, 'message': result.message,
                    'output_resumed': not reloading and body['enabled'] is False}
        finally:
            # A timeout is an unknown outcome; require a new node observation too.
            self.cache.invalidate('teleop_status')

    def wait(self, future):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(2.0):
            future.cancel()
            raise ValueError('ROS service timeout。結果は未確認です。自動再送しません')
        return future.result()

    def nodes(self):
        prefix = self.settings['parameter_node_prefix']
        counts = Counter(namespace.rstrip('/') + '/' + name for name, namespace in self.get_node_names_and_namespaces())
        if self.identity.get('environment') == 'gazebo':
            return ['/atd_gazebo_control'] if counts['/atd_gazebo_control'] == 1 else []
        return sorted(name for name, count in counts.items() if name.startswith(prefix) and count == 1
                      and (name != '/atd_auto_drive' or self.settings.get('drive_tuning')))

    def client(self, node):
        if node == ftg_tuning.NODE:
            if (not self.settings.get('ftg_tuning') or
                    sum(name == 'depth_ftg' and ns == '/' for name, ns in self.get_node_names_and_namespaces()) != 1):
                raise ValueError('FTG ノードを一意に確認できません')
        elif node not in self.nodes():
            raise ValueError('許可 prefix 内の稼働中 node を選択してください')
        if node not in self.parameter_clients:
            self.parameter_clients[node] = ParameterServices(self, node)
        client = self.parameter_clients[node]
        if not client.wait_for_services(timeout_sec=.5):
            raise ValueError('ROS parameter services 未接続')
        return client

    def parameters(self, node, names=None):
        client = self.client(node)
        if names is None:
            names = self.wait(client.call('list_parameters', prefixes=[], depth=0)).result.names
            if node == '/atd_auto_drive':
                names = [n for n in names if n != 'live_line']
            if len(names) > 512:
                raise ValueError('Parameter count exceeds 512')
        elif (not isinstance(names, list) or not 1 <= len(names) <= 64
              or any(not isinstance(name, str) or not name for name in names) or len(set(names)) != len(names)):
            raise ValueError('取得するパラメータ名を重複なく1〜64件指定してください')
        if not names:
            return {'node': node, 'items': []}
        descriptors = self.wait(client.call('describe_parameters', names=names)).descriptors
        values = self.wait(client.call('get_parameters', names=names)).values
        if len(names) != len(descriptors) or len(names) != len(values):
            raise ValueError('指定パラメータの descriptor・現在値を取得できません')
        items = []
        for name, descriptor, value in zip(names, descriptors, values):
            items.append({'name': name, 'value': parameter_value(value), 'type': value.type,
                'read_only': descriptor.read_only, 'allowed': name in self.allowed.get(node, []),
                'description': descriptor.description, 'additional_constraints': descriptor.additional_constraints,
                'integer_range': [{'from_value': r.from_value, 'to_value': r.to_value, 'step': r.step} for r in descriptor.integer_range],
                'floating_point_range': [{'from_value': r.from_value, 'to_value': r.to_value, 'step': r.step} for r in descriptor.floating_point_range]})
        return {'node': node, 'items': items}

    def apply_parameters(self, node, values, *, preset=False):
        if not isinstance(values, dict) or not 1 <= len(values) <= 64:
            raise ValueError('values は1〜64件の parameter object を指定してください')
        if preset and ('operator_paused' in values or not values.keys() <= set(self.allowed.get(node, []))):
            raise ValueError('プリセットには許可された設定項目だけを指定してください')
        names = list(values)
        snapshot = self.parameters(node, names) if preset else self.parameters(node)
        current = {p['name']: p for p in snapshot['items']}
        parameters = []
        for name, value in values.items():
            item = current.get(name)
            if item is None or not item['allowed'] or item['read_only'] or not item['type']:
                raise ValueError('許可されていない、または read_only parameter: ' + name)
            parameters.append(parameter_message(name, value, item))
        result = self.wait(self.client(node).call('set_parameters_atomically', parameters=parameters)).result
        if not result.successful:
            raise ValueError(result.reason or 'ROS node が変更を拒否しました')
        if preset:
            # The descriptors were checked before the atomic set. Only read
            # back the affected values, once, and retain their descriptor data.
            observed = self.wait(self.client(node).call('get_parameters', names=names)).values
            if len(observed) != len(names) or any(v.type != current[n]['type'] for n, v in zip(names, observed)):
                raise ValueError('設定後の現在値を確認できません。自動再送しません')
            reflected = {'node': node, 'items': [dict(current[n], value=parameter_value(v))
                                                 for n, v in zip(names, observed)]}
        else:
            reflected = self.parameters(node)
        actual = {p['name']: p['value'] for p in reflected['items'] if p['name'] in values}
        return {'applied': actual == values, 'requested': values, 'values': actual, **reflected}

    def observation_gid(self, topic_key, node):
        return self.observation_source(topic_key, node)[1]

    def realsense_gid(self):
        endpoints = self.get_publishers_info_by_topic(self.settings['realsense_diagnostics_topic'])
        cameras = [endpoint for endpoint in endpoints if endpoint.node_namespace == '/camera'
                   and endpoint.node_name == 'camera' and any(endpoint.endpoint_gid)]
        return bytes(cameras[0].endpoint_gid).hex() if len(cameras) == 1 else None

    def receive_realsense(self, message, info):
        gid = publisher_gid(info)
        if gid and gid == self.realsense_gid():
            now_ns = self.get_clock().now().nanoseconds
            self.gyro_monitor.diagnostics(message, gid, now_ns)
            previous = self.cache.get('realsense')
            if previous:
                previous['stale'] = ingress_remaining_s(previous, now_ns, self.cache.fresh_s) == 0.
            sample = ingress_sample(message, gid, previous)
            if sample and sample['stamp_ns'] <= now_ns:
                sample['source_age_s'] = (now_ns - sample['stamp_ns']) / 1e9
                self.cache.put('realsense', sample)

    def realsense_status(self, sample, now_ns):
        if not sample:
            return None
        remaining = ingress_remaining_s(sample, now_ns, self.cache.fresh_s)
        if remaining and sample['gid'] != self.realsense_gid():
            remaining = 0.
        return dict(streams=sample['streams'], remaining_s=remaining)

    def receive_jetson_load(self, message, info):
        self.jetson_load.receive(message, publisher_gid(info), time.monotonic())

    def receive_ftg_preview(self, message, info):
        sample = ftg_observation(message.data, publisher_gid(info))
        if sample is not None:
            self.cache.put('ftg_preview', sample)

    def receive_ftg_drive(self, message, info):
        sample = self.ftg_events.drive(message.data, publisher_gid(info))
        if sample is not None:
            self.cache.put('ftg_drive', sample)

    def ftg_status(self, now):
        count, gid = self.observation_source('ftg_preview_topic', '/depth_ftg')
        if count == 0:
            return None
        current = live_preview(self.cache.get('ftg_preview'), gid, now) if gid else None
        planner = self.observation_gid('ftg_decision_topic', '/depth_ftg')
        drive = self.observation_gid('ftg_drive_topic', '/atd_ftg_drive')
        detail = self.ftg_events.snapshot(planner, drive, self.cache.get('ftg_drive'), now)
        return dict(available=bool(gid), current=current, drive_available=bool(drive), **detail)

    def jetson_overview(self, now, auto):
        freshness = self.cache.fresh_s
        load = self.jetson_load.snapshot(self.observation_gid('jetson_diagnostics_topic', '/jtop'),
                                         now, time.monotonic())
        joy = recent_joy(self.cache.get('status'),
                         self.observation_gid('joy_status_topic', self.settings['joy_node']), freshness)
        # An autonomous drive sample already identifies the HOST source. Use the
        # manual monitor for profiles that do not publish autonomous feedback.
        manual = None
        if not auto.get('current') or not auto['current'].get('board'):
            board = drive_monitor(self.cache, None,
                self.observation_gid('joy_drive_status_topic', '/atd_joy_drive'),
                self.observation_gid('pico_status_topic', '/atd_vehicle_interface'), now)['board']
            if board:
                limit = CDC0_TIMEOUT_S if board['source'] == 'cdc0' else CDC1_DEFAULT_TIMEOUT_S
                manual = dict(source=board['control_source'], remaining_s=max(0., limit - board['age_s']))
        return dict(joy=joy, recording=recent_recording(self.cache.recording_status()), drive=manual, load=load)

    def observation_source(self, topic_key, node):
        endpoints = self.get_publishers_info_by_topic(self.settings[topic_key])
        if len(endpoints) == 1:
            endpoint = endpoints[0]
            name = endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
            if name == node and any(endpoint.endpoint_gid):
                return 1, bytes(endpoint.endpoint_gid).hex()
        return len(endpoints), None

    def receive_auto_drive(self, message, info):
        gid = publisher_gid(info)
        if not gid or gid != self.observation_gid('auto_drive_topic', '/atd_auto_drive'):
            self.auto_drive.clear()
            return
        try:
            data = json.loads(message.data) if len(message.data) <= 16384 else None
        except (ValueError, RecursionError):
            data = None
        self.auto_drive.receive(data, gid, time.time_ns(), time.monotonic_ns())

    def receive_gazebo(self, message, info):
        try:
            data = json.loads(message.data) if len(message.data) <= 16384 else None
        except (ValueError, RecursionError):
            return
        self.gazebo_window.receive(data, publisher_gid(info))

    def receive_gazebo_gt(self, message, info):
        try:
            data = json.loads(message.data) if len(message.data) <= 4096 else None
        except (ValueError, RecursionError):
            return
        sample = ground_truth_sample(data, self.settings['gazebo_gt_stream_id'], publisher_gid(info))
        if sample:
            self.cache.put('gazebo_gt', sample)

    def receive_gazebo_hold(self, message, info):
        try:
            data = json.loads(message.data) if len(message.data) <= 1024 else None
        except (ValueError, RecursionError):
            return
        sample = vehicle_hold_sample(data, publisher_gid(info))
        if sample:
            self.cache.put('gazebo_hold', sample)

    def live_line(self, body):
        from uuid import uuid4
        node = '/atd_auto_drive'
        if not self.settings.get('drive_tuning') or body.get('instance_id') != self.identity['instance_id']:
            raise ValueError('地図走行の接続先を確認してください')

        def read():
            params = self.parameters(node, ['drive_session', 'line', 'live_line'])
            values = {p['name']: p['value'] for p in params['items']}
            if not values['drive_session'] or values['live_line'] is None:
                raise ValueError('ライブ編集対応の Jetson ノードを起動してください')
            edit = json.loads(values['live_line'] or '{}')
            return dict(session=values['drive_session'], line=values['line'], revision=edit.get('revision', ''),
                        overlay=edit.get('document'), kind=edit.get('kind'), experiment=edit.get('experiment'))

        before = read()
        key = (before['session'], before['revision'], before['line'])
        previous = getattr(self, '_line_previous', None)
        revert = previous[1] if previous and previous[0] == key else None
        action = body.get('action')
        if action == 'read':
            return dict(before, can_rollback=revert is not None)
        if action not in ('apply', 'rollback') or key != (body.get('session'), body.get('expected'), body.get('previous_line')):
            raise ValueError('走行ノードまたはラインが変更されました。再取得してください')
        candidate = revert if action == 'rollback' else body
        if not candidate or candidate.get('line') not in ('custom', 'centerline', 'raceline'):
            raise ValueError('適用できるラインがありません')
        edit = {k: body[k] for k in ('session', 'expected', 'previous_line', 'map_id', 'map_sha256', 'hdmap_sha256')}
        edit['revision'] = uuid4().hex
        recording = recent_recording(self.cache.recording_status()) or {}
        edit['experiment'] = dict(map_id=edit['map_id'], map_sha256=edit['map_sha256'],
                                  hdmap_sha256=edit['hdmap_sha256'], previous=edit['expected'],
                                  line=candidate['line'], action=action, requested_at=time.time(),
                                  bag=recording.get('bag_path'))
        if candidate.get('overlay') is not None:
            edit.update(document=candidate['overlay'], kind=candidate['kind'])
        elif action == 'apply':
            raise ValueError('候補が空です')
        raw = json.dumps(edit, separators=(',', ':'), allow_nan=False)
        params = [Parameter('line', value=candidate['line']).to_parameter_msg(),
                  Parameter('live_line', value=raw).to_parameter_msg()]
        result = self.wait(self.client(node).call('set_parameters_atomically', parameters=params)).result
        if not result.successful:
            raise ValueError(result.reason or 'ライン更新が拒否されました')
        self._line_previous = ((before['session'], edit['revision'], candidate['line']), before)
        after = read()
        if (after['session'], after['revision'], after['line']) != self._line_previous[0]:
            raise ValueError('反映後の版を確認できません。再取得してください')
        return dict(after, can_rollback=True)

    def dispatch(self, path, method, body):
        if path == '/live/monitoring/status' and method == 'GET':
            from .monitor_archive import status
            expected = os.environ.get('ATD_MONITORING_SESSION', '')
            if self.identity['environment'] == 'gazebo' and not expected:
                return dict(connected=False, message='Gazebo の監視を有効にしてください', frame=None)
            return status(expected=expected)
        # Snapshots share their own lock because a read can expire history. Configuration
        # and service calls stay serialized while ROS waits leave observations available.
        lock = self.observation_lock if method == 'GET' and path in OBSERVATION_PATHS else self.operation_lock
        with lock:
            simulation = self.identity.get('environment') == 'gazebo'
            if simulation:
                if (path, method) not in (('/live/status', 'GET'), ('/live/parameters', 'POST')):
                    raise ValueError('Gazebo bridge はライブ表示とシミュレーターのパラメータに対応します')
                if path == '/live/parameters' and 'values' in body and body.get('instance_id') != self.identity['instance_id']:
                    raise ValueError('Gazebo の試行が切り替わりました。再接続して設定を取得してください')
            if path == '/live/line' and method == 'POST':
                return self.live_line(body)
            tuning_vehicle = (not simulation and path == '/live/parameters' and body.get('node') == '/atd_auto_drive'
                              and 'values' in body)
            if (tuning_vehicle or path.startswith(('/teleop/', '/propo/', '/vehicle/'))) and method in ('PUT', 'POST'):
                if type(body.get('instance_id')) is not str or body['instance_id'] != self.identity['instance_id']:
                    raise ValueError('Jetson bridge の接続先が変更されています。状態と設定を再取得してください')
            if path == '/setup/progress' and method == 'GET':
                from .setup_progress import jetson_checks
                return jetson_checks(vehicle_profile=self.settings['vehicle_profile_path'],
                                     auto_calibration_path=self.settings['auto_calibration_path'],
                                     feedforward_path=self.settings['feedforward_path'])
            if path == '/live/status' and method == 'GET':
                camera = None if simulation else self.cache.get('realsense')
                now_ns = self.get_clock().now().nanoseconds
                now = now_ns * 1e-9
                live = live_observations(self.cache, self.count_publishers(self.settings['localization_topic']), now)
                plan = live_plan(self.cache, self.count_publishers(self.settings['planning_topic']), live['localization'], now)
                if simulation:
                    gid = self.observation_gid('gazebo_control_topic', '/atd_gazebo_control')
                    snapshot = self.gazebo_window.snapshot(now, gid)
                    gt_gid = (self.observation_gid('gazebo_gt_topic', '/atd_gazebo_closed_loop_paths')
                              if self.settings['gazebo_gt_stream_id'] else None)
                    snapshot['ground_truth'] = live_gazebo_sample(self.cache, 'gazebo_gt', now, gt_gid)
                    plant_gid = self.observation_gid('gazebo_hold_topic', '/atd_gazebo_actuators')
                    snapshot['vehicle_hold'] = live_gazebo_sample(self.cache, 'gazebo_hold', now, plant_gid)
                    snapshot['pause_supported'] = bool(plant_gid and
                        'operator_paused' in self.allowed.get('/atd_gazebo_control', []))
                    control = None
                    if snapshot['current'] and snapshot['current']['state'] == 'driving':
                        count, pursuit_gid = self.observation_source('control_topic', '/atd_gazebo_control')
                        if pursuit_gid:
                            control = live_control(self.cache, count, plan, now, gid=pursuit_gid)
                    return {**live, 'planning': plan, 'gazebo': snapshot, 'control': control,
                            'parameter_nodes': self.nodes(), 'topics': [self.settings[k] for k in
                            ('localization_topic', 'planning_topic', 'gazebo_control_topic', 'control_topic')]}
                count, gid = self.observation_source('auto_drive_topic', '/atd_auto_drive')
                auto = self.auto_drive.current(gid, time.time_ns(), time.monotonic_ns(), count)
                return {**live, 'planning': plan, 'rpm_imu_velocity': self.rpm_imu_velocity(now),
                        'realsense': self.realsense_status(camera, now_ns), 'auto_drive': auto, 'ftg': self.ftg_status(now),
                        'jetson_overview': self.jetson_overview(now, auto),
                        'control': live_control(self.cache, self.count_publishers(self.settings['control_topic']), plan, now),
                        'speed_control': self.speed_window.current(self.count_publishers(self.settings['speed_control_topic']), plan, now),
                        'parameter_nodes': self.nodes(), 'topics': [self.settings[k] for k in
                            ('odometry_topic', 'pose_topic', 'velocity_topic', 'rpm_imu_odometry_topic',
                             'localization_topic', 'planning_topic',
                             'control_topic', 'speed_control_topic', 'auto_drive_topic')]}
            if path == '/live/speed-table' and method == 'PUT':
                if body.get('instance_id') != self.identity['instance_id'] or not isinstance(body.get('table'), dict):
                    raise ValueError('接続中の Jetson と採用した校正表を確認してください')
                client = self.speed_table_client
                if not client.wait_for_service(timeout_sec=.5) or self.count_services(client.srv_name) != 1:
                    raise ValueError('Jetson で速度監視を含む localization を一つ起動してください')
                request = client.srv_type.Request(table_json=json.dumps(body['table'], allow_nan=False))
                result = self.wait(client.call_async(request))
                if not result.saved:
                    raise ValueError(result.message)
                if (result.proposal_sha256 != body['table'].get('proposal_sha256')
                        or result.run_id != body['table'].get('run_id')):
                    raise ValueError('Jetson が保存した校正表の出典が選択と一致しません')
                return dict(saved=True, run_id=result.run_id, proposal_sha256=result.proposal_sha256)
            if path == '/live/ftg-tuning' and method == 'POST':
                return ftg_tuning.operate(self, body)
            if path == '/live/parameters' and method == 'POST':
                if body.get('node') == ftg_tuning.NODE:
                    raise ValueError('FTG は専用の調整画面を使ってください')
                if body.get('operation') == 'preset' or 'preset_values' in body:
                    if (set(body) != {'operation', 'node', 'instance_id', 'target', 'preset_values'}
                            or body.get('operation') != 'preset' or body['target'] != self.identity['environment']
                            or body['instance_id'] != self.identity['instance_id']):
                        raise ValueError('プリセットの接続先が変更されています。状態を再取得してください')
                    return self.apply_parameters(body['node'], body['preset_values'], preset=True)
                values = body.get('values')
                if isinstance(values, dict) and 'operator_paused' in values:
                    if (not simulation or body.get('node') != '/atd_gazebo_control'
                            or type(values['operator_paused']) is not bool):
                        raise ValueError('停車・再開は Gazebo 車両だけに指定できます')
                    gid = self.observation_gid('gazebo_hold_topic', '/atd_gazebo_actuators')
                    if not gid:
                        raise ValueError('停車に対応する Gazebo 車両を確認できません')
                    if not values['operator_paused']:
                        now_s = self.get_clock().now().nanoseconds * 1e-9
                        sample = live_gazebo_sample(self.cache, 'gazebo_hold', now_s, gid)
                        if not sample or not sample['held']:
                            raise ValueError('Gazebo 車両の停車確認を待ってから再開してください')
                if 'values' in body:
                    return self.apply_parameters(body.get('node'), values)
                return self.parameters(body.get('node'), body['names']) if 'names' in body else self.parameters(body.get('node'))
            if path == '/esc/status' and method == 'GET':
                return {'enabled': self.settings['esc_trials_enabled'], **self.esc_trials.status()}
            if path == '/esc/prepare' and method == 'POST':
                if not self.settings['esc_trials_enabled']:
                    raise ValueError('Jetson で bringup.sh esc-trial を起動してください')
                if body.get('instance_id') != self.identity['instance_id']:
                    raise ValueError('接続先が変わりました。試験状態を再取得してください')
                if set(body) == {'calibration', 'instance_id'} and body['calibration'] == 'tble-04sr':
                    return {'enabled': True, **self.esc_trials.prepare_calibration()}
                if set(body) != {'steps', 'instance_id'}:
                    raise ValueError('手順と接続先を指定してください')
                return {'enabled': True, **self.esc_trials.prepare(body['steps'])}
            if path == '/esc/request-start' and method == 'POST':
                if not self.settings['esc_trials_enabled'] or body.get('instance_id') != self.identity['instance_id']:
                    raise ValueError('現在の Jetson の試験セッションを確認してください')
                if set(body) not in ({'id', 'instance_id', 'permit'}, {'id', 'instance_id', 'permit', 'isolated'}):
                    raise ValueError('試験 ID、接続先と端末の開始許可を指定してください')
                return {'enabled': True, **self.esc_trials.request_ui_start(
                    body['id'], body['permit'], isolated=body.get('isolated', False))}
            if path == '/esc/calibration-check' and method == 'POST':
                if not self.settings['esc_trials_enabled'] or body.get('instance_id') != self.identity['instance_id']:
                    raise ValueError('現在の Jetson の試験セッションを確認してください')
                if set(body) != {'id', 'instance_id', 'permit', 'step_index'}:
                    raise ValueError('校正セッションと確認段階を指定してください')
                return self.esc_trials.calibration_check(body['id'], body['permit'], body['step_index'])
            if path == '/esc/confirm-stopped' and method == 'POST':
                if not self.settings['esc_trials_enabled'] or body.get('instance_id') != self.identity['instance_id']:
                    raise ValueError('現在の Jetson の試験セッションを確認してください')
                if set(body) != {'id', 'instance_id', 'step_index'}:
                    raise ValueError('試験と停止確認ステップを指定してください')
                return {'enabled': True, **self.esc_trials.request_ui_stop_confirmation(body['id'], body['step_index'])}
            if path == '/esc/cancel' and method == 'POST':
                return {'enabled': self.settings['esc_trials_enabled'], **self.esc_trials.cancel(body.get('id'))}
            if path == '/input/status' and method == 'GET':
                result = self.cache.input_status()
                result['drive_monitor'] = drive_monitor(
                    self.cache, self.observation_gid('teleop_command_topic', self.settings['teleop_node']),
                    self.observation_gid('joy_drive_status_topic', '/atd_joy_drive'),
                    self.observation_gid('pico_status_topic', '/atd_vehicle_interface'), time.time())
                return result
            if path == '/teleop/status' and method == 'GET':
                return self.cache.teleop_status()
            if path == '/teleop/profile' and method == 'GET':
                return self.teleop_profiles.read(self.cache.teleop_status())
            if path == '/teleop/profile' and method == 'PUT':
                return self.teleop_profiles.write(body.get('profile'), body.get('revision'), self.cache.teleop_status())
            if path in ('/teleop/reload', '/teleop/configure') and method == 'POST':
                return self.configure_teleop(path, body)
            if path == '/propo/status' and method == 'GET':
                result = self.cache.propo_status()
                self.rc_until = time.monotonic() + 3.
                board = result.get('board') or {}
                with self.rc_lock:
                    same = self.rc_source == (board.get('serial'), board.get('instance_id'))
                    result['rc_samples'] = list(self.rc_rows) if same and result['rc_valid'] else []
                return result
            if path == '/propo/calibration' and method == 'POST':
                from .pico_settings import change_settings
                return change_settings(self, body)
            if path == '/propo/profile' and method == 'GET':
                return self.propo_profiles.read(self.cache.propo_status())
            if path == '/propo/profile' and method == 'PUT':
                return self.propo_profiles.write(body.get('profile'), body.get('revision'), self.cache.propo_status())
            if path in ('/propo/reload', '/propo/configure') and method == 'POST':
                return self.configure_propo(path, body)
            if path == '/vehicle/auto-calibration-input' and method == 'GET':
                return calibration_input(self.cache, self.observation_gid('joy_drive_status_topic', '/atd_joy_drive'),
                                         self.observation_gid('pico_status_topic', '/atd_vehicle_interface'), time.time())
            if path == '/vehicle/drive-files' and method in ('GET', 'POST'):
                from .drive_files import drive_files
                return drive_files(self, method, body)
            if path == '/vehicle/rpm-calibration':
                gid = self.observation_gid('pico_status_topic', '/atd_vehicle_interface')
                board = self.cache.propo_status()['board']
                if method == 'GET':
                    return self.rpm_calibration.status(board, gid)
                if method == 'POST':
                    return self.rpm_calibration.operate(body, board, gid)
            if path == '/vehicle/status' and method == 'GET':
                return self.cache.vehicle_status()
            if path == '/vehicle/profile' and method == 'GET':
                return self.vehicle_profiles.read(self.cache.vehicle_status())
            if path == '/vehicle/profile' and method == 'PUT':
                if 'floor_correction' in body:
                    return self.vehicle_profiles.save_floor_correction(body, self.cache.vehicle_status())
                return self.vehicle_profiles.write(body.get('profile'), body.get('revision'), self.cache.vehicle_status())
            if path == '/camera/gyro' and method == 'GET':
                return self.gyro_monitor.snapshot()
            if path == '/camera/calibration' and method == 'GET':
                frame = self.cache.get('calibration_frame')
                return dict(frame=frame if frame and not frame['stale'] else None,
                            recording=recent_recording(self.cache.recording_status()))
            if path == '/recording/status' and method == 'GET':
                return self.cache.recording_status()
            if path == '/input/profile' and method == 'GET':
                return self.profiles.read()
            if path == '/input/profile' and method == 'PUT':
                return self.profiles.write(body.get('profile'), body.get('revision'), self.cache.input_status())
            if path in ('/input/reload', '/input/configure') and method == 'POST':
                client = self.joy_clients['reload' if path.endswith('reload') else 'configure']
                if not client.wait_for_service(timeout_sec=.5):
                    raise ValueError('Joy service 未接続。成功とは扱いません')
                if path.endswith('reload'):
                    state = self.cache.input_status().get('status')
                    if not state or state['stale'] or state.get('configuring') is not True:
                        raise ValueError('新鮮な Joy 設定モード状態が必要です')
                    if not self.profiles.read()['saved']:
                        raise ValueError('入力配置を保存してから再読込してください')
                    if state.get('profile_path') != str(self.profiles.path):
                        raise ValueError('Joy node と bridge の profile_path が一致しません')
                    request = Trigger.Request()
                else:
                    if type(body.get('enabled')) is not bool:
                        raise ValueError('enabled は bool で指定してください')
                    request = SetBool.Request(data=body['enabled'])
                result = self.wait(client.call_async(request))
                if not result.success:
                    raise ValueError(result.message or 'Joy node が操作を拒否しました')
                # Await the next status publication before accepting another profile write.
                self.cache.invalidate('status')
                return {'applied': result.success, 'message': result.message, 'output_resumed': path.endswith('configure') and body['enabled'] is False}
            raise ValueError('Unsupported bridge route or method')


def handler(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            self.handle_request()

        def do_POST(self):
            self.handle_request()

        def do_PUT(self):
            self.handle_request()

        def handle_request(self):
            nonce = self.headers.get('X-ATD-Request', '')
            payload = {'identity': node.identity, 'request_id': nonce}
            status = 200
            try:
                if not re.fullmatch('[0-9a-f]{32}', nonce):
                    raise ValueError('SSH adapter request identity required')
                length = int(self.headers.get('Content-Length', '0'))
                limit = 262144 if self.path in ('/live/speed-table', '/vehicle/drive-files') else 65536
                if self.path == '/live/line':
                    limit = 786432
                if not 0 <= length <= limit:
                    raise ValueError('Request too large')
                if self.command != 'GET' and self.headers.get('Content-Type') != 'application/json':
                    raise ValueError('JSON content-type required')
                body = json.loads(self.rfile.read(length)) if length else {}
                if not isinstance(body, dict):
                    raise ValueError('JSON object required')
                payload['data'] = node.dispatch(self.path, self.command, body)
            except Exception as exc:
                payload['error'] = str(exc)
                status = 400
            try:
                data = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode()
            except ValueError:
                status = 503
                data = json.dumps({'identity': node.identity, 'request_id': nonce, 'error': 'Non-finite ROS sample'}).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
    return Handler


def main():
    node = BridgeNode()
    try:
        with ThreadingHTTPServer(('127.0.0.1', node.settings['port']), handler(node)) as server:
            server.daemon_threads = True
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                while True:
                    node.spin_once(timeout_sec=.1)
            except KeyboardInterrupt:
                pass
            finally:
                server.shutdown()
    finally:
        node.destroy_node()
