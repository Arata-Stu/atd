"""Portable configuration/launch contract checks; these do not run ROS."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
IMU_TOPICS = {'/camera/camera/' + suffix for suffix in ('accel/sample', 'gyro/sample', 'imu')}


class RecordingContractTest(unittest.TestCase):
    def config(self, profile):
        return yaml.safe_load((PACKAGE / 'config' / f'{profile}.yaml').read_text())['/atd_recording_node']['ros__parameters']

    def test_all_profiles_are_explicit_and_exclude_own_status(self):
        for profile in ('mapping', 'calibration', 'inputs'):
            with self.subTest(profile=profile):
                config = self.config(profile)
                topics = config['topics']
                self.assertEqual(config['profile_name'], profile)
                self.assertEqual(config['record_root'], '/data/record/rosbags')
                self.assertEqual(len(topics), len(set(topics)))
                self.assertTrue(all(value.startswith('/') for value in topics))
                self.assertNotIn('/recording/status', topics)
                self.assertNotIn('all_topics', config)
                required = config.get('required_topics', [])
                self.assertEqual(len(required), len(config.get('required_types', [])))
                self.assertTrue(set(required) <= set(topics))
                best_effort = set(config.get('best_effort_topics', []))
                transient = set(config.get('transient_local_topics', []))
                self.assertTrue(best_effort <= set(topics))
                self.assertTrue(transient <= set(topics))
                self.assertFalse(best_effort & transient)
                self.assertEqual(transient, {'/tf_static'})
                self.assertTrue({'/teleop/events', '/rc/events', '/vehicle/pico/telemetry'} <= set(topics))
                # CDC0 の報告と Joy 操作は、使った機器に応じて片側だけでも記録する。
                manual_drive = {'/vehicle/joy_drive/status', '/teleop/command'}
                self.assertTrue(manual_drive <= set(topics))
                self.assertTrue(manual_drive.isdisjoint(required))
                self.assertIn('/vehicle/joy_drive/status', best_effort)
                self.assertIn('/localization/status', topics)
                self.assertNotIn('/localization/status', required)
                self.assertNotIn('/localization/rpm_imu/odom', required)
                self.assertIn('/system/jetson/diagnostics', topics)
                self.assertNotIn('/system/jetson/diagnostics', required)
                self.assertEqual('/diagnostics' in topics, profile in ('mapping', 'calibration'))
                self.assertNotIn('/diagnostics', required)
                autonomous = {'/planning/status', '/control/status', '/control/speed_status', '/vehicle/auto_drive/status'}
                self.assertTrue(autonomous <= set(topics))
                self.assertTrue(autonomous.isdisjoint(required))

    def test_all_bundled_configs_record_imu_rpm_and_ekf_odometry(self):
        for path in sorted((PACKAGE / 'config').glob('*.yaml')):
            with self.subTest(config=path.stem):
                config = self.config(path.stem)
                self.assertTrue(IMU_TOPICS <= set(config['best_effort_topics']))
                self.assertTrue(IMU_TOPICS | {'/vehicle/pico/telemetry', '/localization/rpm_imu/odom'}
                                <= set(config['topics']))

    def test_camera_calibration_requires_only_selected_images_info_and_static_tf(self):
        for profile in ('stereo_calib', 'stereo_rgb_calib'):
            config = self.config(profile)
            self.assertEqual(config['profile_name'], profile)
            required = dict(zip(config['required_topics'], config['required_types'], strict=True))
            expected = {'/tf_static': 'tf2_msgs/msg/TFMessage'}
            for camera in ['infra1', 'infra2'] + (['color'] if profile == 'stereo_rgb_calib' else []):
                prefix = '/camera/camera/' + camera + '/'
                expected[prefix + 'camera_info'] = 'sensor_msgs/msg/CameraInfo'
                expected[prefix + ('image_raw' if camera == 'color' else 'image_rect_raw')] = 'sensor_msgs/msg/Image'
            self.assertEqual(required, expected)
            self.assertTrue(set(expected) <= set(config['topics']))
            self.assertEqual(any('/color/' in t for t in config['topics']), profile == 'stereo_rgb_calib')
            self.assertEqual(config['transient_local_topics'], ['/tf_static'])

    def test_mapping_requires_stereo_and_static_tf(self):
        config = self.config('mapping')
        required = dict(zip(config['required_topics'], config['required_types']))
        self.assertEqual(required['/tf_static'], 'tf2_msgs/msg/TFMessage')
        for eye in ('infra1', 'infra2'):
            for suffix, typename in (('image_rect_raw', 'Image'), ('camera_info', 'CameraInfo')):
                topic = f'/camera/camera/{eye}/{suffix}'
                self.assertEqual(required[topic], f'sensor_msgs/msg/{typename}')
                self.assertIn(topic, config['best_effort_topics'])
        self.assertEqual(len(required), 5)

    def test_experiment_profiles_keep_diagnostics_and_isolate_extra_streams(self):
        limited = self.config('experiment_limited')
        full = self.config('experiment_full')
        self.assertIs(limited['trace_stereo_receives'], True)
        self.assertIs(full['trace_stereo_receives'], True)
        self.assertFalse(self.config('mapping').get('trace_stereo_receives', False))
        self.assertEqual(limited['required_topics'], self.config('mapping')['required_topics'])
        self.assertEqual(set(limited['topics']) - set(limited['required_topics']),
                         IMU_TOPICS | {'/tf', '/diagnostics', '/system/jetson/diagnostics',
                                       '/vehicle/pico/telemetry', '/localization/rpm_imu/odom'})
        extra = ('color/image_raw', 'color/camera_info', 'depth/image_rect_raw', 'depth/camera_info')
        self.assertEqual(set(full['topics']) - set(limited['topics']),
                         {'/camera/camera/' + topic for topic in extra})
        for config in (limited, full):
            self.assertEqual(config['profile_name'], 'mapping')
            required = dict(zip(config['required_topics'], config['required_types'], strict=True))
            self.assertTrue(set(required) <= set(config['topics']))
            self.assertEqual(set(config['best_effort_topics']),
                             {topic for topic in config['topics'] if topic.startswith('/camera/')})
        self.assertEqual(required['/camera/camera/depth/image_rect_raw'], 'sensor_msgs/msg/Image')

    def test_calibration_adds_imu_and_raw_board_telemetry(self):
        config = self.config('calibration')
        required = dict(zip(config['required_topics'], config['required_types']))
        self.assertEqual(required['/camera/camera/accel/sample'], 'sensor_msgs/msg/Imu')
        self.assertEqual(required['/camera/camera/gyro/sample'], 'sensor_msgs/msg/Imu')
        self.assertEqual(required['/vehicle/pico/telemetry'], 'atd_interfaces/msg/PicoTelemetry')
        self.assertTrue(set(self.config('mapping')['required_topics']) <= set(required))

    def test_inputs_does_not_require_camera_or_manufacture_own_messages(self):
        config = self.config('inputs')
        self.assertFalse(config.get('required_topics', []))
        self.assertEqual({topic for topic in config['topics'] if topic.startswith('/camera/')},
                         IMU_TOPICS)
        self.assertNotIn('/recording/status', config['topics'])

    def launch_module(self):
        class Action:
            def __init__(self, **kwargs):
                self.kwargs = kwargs

        class Argument:
            def __init__(self, name, **kwargs):
                self.name, self.kwargs = name, kwargs

        class Configuration:
            def __init__(self, name):
                self.name = name

            def perform(self, context):
                return context[self.name]

        modules = {
            'ament_index_python': types.ModuleType('ament_index_python'),
            'ament_index_python.packages': types.SimpleNamespace(get_package_share_directory=lambda name: str(PACKAGE)),
            'launch': types.SimpleNamespace(LaunchDescription=lambda actions: actions),
            'launch.actions': types.SimpleNamespace(DeclareLaunchArgument=Argument, OpaqueFunction=Action),
            'launch.substitutions': types.SimpleNamespace(LaunchConfiguration=Configuration),
            'launch_ros': types.ModuleType('launch_ros'),
            'launch_ros.actions': types.SimpleNamespace(LoadComposableNodes=Action, Node=Action),
            'launch_ros.descriptions': types.SimpleNamespace(ComposableNode=Action),
        }
        with patch.dict(sys.modules, modules):
            spec = importlib.util.spec_from_file_location('recording_launch_test', PACKAGE / 'launch' / 'recording.launch.py')
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        return module

    def test_launch_default_and_supported_profiles(self):
        module = self.launch_module()
        declarations = {action.name: action.kwargs for action in module.generate_launch_description() if hasattr(action, 'name')}
        self.assertEqual(declarations['profile']['default_value'], 'mapping')
        self.assertEqual(set(declarations['profile']['choices']), {'mapping', 'calibration', 'inputs', 'stereo_calib', 'stereo_rgb_calib'})
        self.assertEqual(declarations['config']['default_value'], '')
        self.assertEqual(declarations['max_cache_bytes']['default_value'], '')
        self.assertEqual(declarations['stereo_ir_queue_depth']['default_value'], '')
        self.assertEqual(declarations['stereo_ir_reliability']['default_value'], '')
        for profile in declarations['profile']['choices']:
            node = module.start({'profile': profile, 'config': '', 'max_cache_bytes': '',
                                 'stereo_ir_queue_depth': '', 'stereo_ir_reliability': '',
                                 'target_container': '', 'default_stereo_ir_reliability': ''})[0]
            self.assertEqual(node.kwargs['package'], 'atd_recording')
            self.assertEqual(node.kwargs['executable'], 'atd_recording_node')
            self.assertEqual(node.kwargs['parameters'], [str(PACKAGE / 'config' / f'{profile}.yaml')])

    def test_launch_loads_the_registered_manager_in_the_selected_container(self):
        module = self.launch_module()
        context = dict(profile='mapping', config='', max_cache_bytes='67108864',
                       stereo_ir_queue_depth='10', stereo_ir_reliability='reliable',
                       target_container='/atd_recording_camera_container', default_stereo_ir_reliability='')
        loader, = module.start(context)
        self.assertEqual(loader.kwargs['target_container'], context['target_container'])
        component, = loader.kwargs['composable_node_descriptions']
        self.assertEqual(component.kwargs['plugin'], 'atd_recording::RecordingManager')
        self.assertEqual(component.kwargs['name'], 'atd_recording_node')
        self.assertEqual(component.kwargs['namespace'], '/')
        self.assertEqual(component.kwargs['parameters'], [str(PACKAGE / 'config/mapping.yaml'), {
            'max_cache_bytes': 67108864, 'stereo_ir_queue_depth': 10, 'stereo_ir_reliability': 'reliable'}])

    def test_explicit_config_absolute_existing_only(self):
        module = self.launch_module()
        with self.assertRaises(ValueError):
            module.start({'profile': 'mapping', 'config': 'relative.yaml'})
        with tempfile.TemporaryDirectory(prefix='atd-record-launch-') as temporary:
            path = Path(temporary) / 'config.yaml'
            with self.assertRaises(FileNotFoundError):
                module.start({'profile': 'mapping', 'config': str(path)})
            path.write_text('/atd_recording_node:\n  ros__parameters:\n    profile_name: inputs\n')
            context = {'profile': 'mapping', 'config': str(path), 'max_cache_bytes': '',
                       'stereo_ir_queue_depth': '', 'stereo_ir_reliability': '', 'target_container': '',
                       'default_stereo_ir_reliability': ''}
            self.assertEqual(module.start(context)[0].kwargs['parameters'], [str(path)])
            path.write_text('/atd_recording_node:\n  ros__parameters:\n    max_cache_bytes: 67108864\n')
            for value in (1, 268435456, 536870912, 1073741824):
                with self.subTest(value=value):
                    node = module.start(dict(context, max_cache_bytes=str(value)))[0]
                    self.assertEqual(node.kwargs['parameters'], [str(path), {'max_cache_bytes': value}])
            for value in ('0', '-1', '1073741825', '256MiB', '1.5'):
                with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'max_cache_bytes'):
                    module.start(dict(context, max_cache_bytes=value))
            for depth in (10, 50):
                with self.subTest(depth=depth):
                    node = module.start(dict(context, max_cache_bytes='67108864',
                                             stereo_ir_queue_depth=str(depth)))[0]
                    self.assertEqual(node.kwargs['parameters'], [
                        str(path), {'max_cache_bytes': 67108864, 'stereo_ir_queue_depth': depth}])
            with self.assertRaisesRegex(ValueError, 'stereo_ir_queue_depth'):
                module.start(dict(context, stereo_ir_queue_depth='20'))
            for reliability in ('best_effort', 'reliable'):
                with self.subTest(reliability=reliability):
                    node = module.start(dict(context, stereo_ir_reliability=reliability))[0]
                    self.assertEqual(node.kwargs['parameters'], [str(path), {'stereo_ir_reliability': reliability}])
            with self.assertRaisesRegex(ValueError, 'stereo_ir_reliability'):
                module.start(dict(context, stereo_ir_reliability='system_default'))
            path.write_text('/atd_recording_node:\n  ros__parameters:\n    stereo_ir_reliability: best_effort\n')
            manual = module.start(dict(context, default_stereo_ir_reliability='reliable'))[0]
            self.assertEqual(manual.kwargs['parameters'], [str(path), {'default_stereo_ir_reliability': 'reliable'}])


if __name__ == '__main__':
    unittest.main()
