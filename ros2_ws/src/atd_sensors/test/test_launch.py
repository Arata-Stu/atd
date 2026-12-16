from contextlib import contextmanager
from copy import deepcopy
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

from atd_sensors.profile import DEFAULTS, OVERRIDE_ARGUMENTS


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.__dict__.update(kwargs)


class Configuration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context[self.name]


@contextmanager
def loaded_launch():
    def module(name, **members):
        value = types.ModuleType(name)
        value.__dict__.update(members)
        return value
    modules = {
        'ament_index_python': module('ament_index_python'),
        'ament_index_python.packages': module('ament_index_python.packages',
            get_package_share_directory=lambda name: '/share/' + name),
        'launch': module('launch', LaunchDescription=Action),
        'launch.actions': module('launch.actions', DeclareLaunchArgument=Action, GroupAction=Action,
            IncludeLaunchDescription=Action, LogInfo=Action, OpaqueFunction=Action),
        'launch.launch_description_sources': module('launch.launch_description_sources',
                                                    PythonLaunchDescriptionSource=Action),
        'launch.substitutions': module('launch.substitutions', LaunchConfiguration=Configuration),
        'launch_ros.actions': module('launch_ros.actions', LoadComposableNodes=Action, SetParameter=Action),
        'launch_ros.descriptions': module('launch_ros.descriptions', ComposableNode=Action),
    }
    path = Path(__file__).resolve().parents[1] / 'launch/d455.launch.py'
    with patch.dict(sys.modules, modules):
        spec = importlib.util.spec_from_file_location('camera_launch_test', path)
        value = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(value)
        yield value


class CameraLaunchTests(unittest.TestCase):
    def context(self):
        return {'config': '/tmp/requested.yaml', 'serial': '', 'target_container': '', 'calibration_mode': '', 'diagnostics_period': '1.0',
                'emitter_enabled': 'false', **{key: '' for key in OVERRIDE_ARGUMENTS}}

    def test_calibration_preview_uses_same_container_and_serial(self):
        settings = deepcopy(DEFAULTS)
        settings['serial'] = '123456'
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=settings), \
                patch.object(launch.probe, 'validate', return_value=settings), \
                patch.object(launch.probe, 'reference', return_value={'serial': '123456'}) as read, \
                patch.object(launch, 'run_path', return_value={'configurable_parameters': []}):
            for mode in ('stereo_calib', 'stereo_rgb_calib'):
                group, = launch.start_camera(dict(self.context(), target_container='/cam', calibration_mode=mode))
                camera, preview = group.actions[0].composable_node_descriptions
                read.assert_called_with(settings, mode == 'stereo_rgb_calib')
                self.assertEqual(preview.parameters[0]['mode'], mode)
                self.assertEqual(preview.extra_arguments, camera.extra_arguments)
                self.assertTrue(preview.parameters[0]['reference_json'].startswith('json:'))

    def test_emitter_override_is_integer_and_does_not_persist(self):
        settings = deepcopy(DEFAULTS)
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=settings), \
                patch.object(launch.probe, 'validate', side_effect=lambda value: {**value, 'serial': '123456'}), \
                patch.object(launch, 'run_path', return_value={'configurable_parameters': []}):
            for target in ('/atd_ftg_container', ''):
                for requested, expected in [('true', 1), ('false', 0)]:
                    group, = launch.start_camera(dict(self.context(), target_container=target,
                                                      enable_depth='true', emitter_enabled=requested))
                    first = group.actions[0]
                    actual = (first.composable_node_descriptions[0].parameters[0]['depth_module.emitter_enabled']
                              if target else first.value)
                    self.assertIs(type(actual), int)
                    self.assertEqual(actual, expected)
        self.assertEqual(settings, DEFAULTS)

    def test_alternating_requires_compatible_driver_and_matched_stereo_depth(self):
        names = ('depth_module.infra_profile', 'depth_module.depth_profile', 'enable_depth',
                 'enable_infra1', 'enable_infra2', 'gyro_fps', 'accel_fps')
        defaults = [{'name': key, 'default': ''} for key in names]
        context = dict(self.context(), target_container='/atd_ftg_container', emitter_enabled='alternating')
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=deepcopy(DEFAULTS)), \
                patch.object(launch.probe, 'validate', side_effect=lambda value: {**value, 'serial': '123456'}), \
                patch.object(launch, 'run_path', return_value={'configurable_parameters': defaults}), \
                patch.object(launch.Path, 'is_file', return_value=False) as marker:
            with self.assertRaisesRegex(ValueError, 'ドライバー'):
                launch.start_camera(context)
            marker.return_value = True
            for override in (dict(target_container=''), dict(enable_depth='false'), dict(enable_infra2='false'),
                             dict(infra_profile='640x480x90', depth_profile='640x480x60')):
                with self.assertRaises(ValueError):
                    launch.start_camera(dict(context, **override))
            for profile, fps in [('', 60), ('640x480x90', 90)]:
                group, = launch.start_camera(dict(context, infra_profile=profile))
                params, = group.actions[0].composable_node_descriptions[0].parameters
                for key in names[:2]:
                    self.assertEqual(params[key], f'640,480,{fps}')
                for key in (*names[2:5], 'atd_emitter_split', 'depth_module.emitter_on_off'):
                    self.assertIs(params[key], True)
                self.assertEqual(params['depth_module.emitter_enabled'], 1)
                self.assertFalse(params['enable_sync'])
                self.assertFalse(params['depth_module.hdr_enabled'])
                self.assertEqual((params['gyro_fps'], params['accel_fps']), (400, 200))

    def test_exact_sdk_validation_precedes_official_driver_with_requested_parameters(self):
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=deepcopy(DEFAULTS)), \
                patch.object(launch.probe, 'validate', side_effect=lambda value: {**value, 'serial': '123456'}) as validate:
            context = self.context()
            context['infra_profile'] = '848x480x60'
            context.update(config_file='/tmp/unvalidated.yaml', json_file_path='/tmp/unvalidated.json',
                           rosbag_filename='/tmp/unvalidated.bag')
            actions = launch.start_camera(context)
        validate.assert_called_once()
        self.assertEqual(validate.call_args.args[0]['streams']['infra1']['width'], 848)
        self.assertEqual(len(actions), 1)
        self.assertTrue(actions[0].scoped)
        self.assertFalse(actions[0].forwarding)
        emitter, toggle, include = actions[0].actions
        self.assertEqual(toggle.name, 'depth_module.emitter_on_off')
        self.assertIs(toggle.value, False)
        self.assertEqual(emitter.name, 'depth_module.emitter_enabled')
        self.assertIs(type(emitter.value), int)
        self.assertEqual(emitter.value, 0)
        self.assertEqual(include.args[0].args[0], '/share/realsense2_camera/launch/rs_launch.py')
        parameters = dict(include.launch_arguments)
        self.assertEqual(parameters['depth_module.infra_profile'], '848,480,60')
        self.assertEqual(parameters['serial_no'], '_123456')
        self.assertEqual(parameters['camera_namespace'], 'camera')
        self.assertEqual(parameters['camera_name'], 'camera')
        self.assertEqual(parameters['publish_tf'], 'true')
        self.assertEqual(parameters['diagnostics_period'], '1.0')
        self.assertTrue({'config_file', 'json_file_path', 'rosbag_filename'}.isdisjoint(parameters))

    def test_component_uses_upstream_typed_defaults_and_only_validated_overrides(self):
        defaults = [{'name': key, 'default': value} for key, value in {
            'depth_module.exposure': '8500', 'rosbag_filename': "''", 'enable_color': 'false',
            'serial_no': "''", 'reconnect_timeout': '6.', 'depth_module.infra_profile': '0,0,0',
            'diagnostics_period': '0.0', 'tf_prefix': ''}.items()]
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=deepcopy(DEFAULTS)), \
                patch.object(launch.probe, 'validate', side_effect=lambda value: {**value, 'serial': '001234'}), \
                patch.object(launch, 'run_path', return_value={'configurable_parameters': defaults}):
            context = dict(self.context(), target_container='/atd_localization_container', rosbag_filename='other.bag')
            group, = launch.start_camera(context)
        self.assertTrue(group.scoped)
        self.assertFalse(group.forwarding)
        loader, = group.actions
        self.assertEqual(loader.target_container, context['target_container'])
        camera, = loader.composable_node_descriptions
        self.assertEqual((camera.namespace, camera.name, camera.plugin), ('camera', 'camera', 'realsense2_camera::RealSenseNodeFactory'))
        self.assertEqual(camera.extra_arguments, [{'use_intra_process_comms': True}])
        params, = camera.parameters
        self.assertIs(type(params['depth_module.emitter_enabled']), int)
        self.assertEqual(params['depth_module.emitter_enabled'], 0)
        self.assertIs(params['enable_color'], True)
        self.assertEqual(params['diagnostics_period'], 1.0)
        self.assertEqual((params['depth_module.exposure'], params['reconnect_timeout'], params['rosbag_filename']), (8500, 6., ''))
        self.assertEqual(params['tf_prefix'], '')
        self.assertEqual((params['serial_no'], params['depth_module.infra_profile']), ('_001234', '640,480,90'))

    def test_all_off_requires_no_camera_sdk_and_starts_no_driver(self):
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=deepcopy(DEFAULTS)), \
                patch.object(launch.probe, 'validate') as validate:
            context = self.context()
            context.update({key: 'false' for key in OVERRIDE_ARGUMENTS if key.startswith('enable_')})
            actions = launch.start_camera(context)
        validate.assert_not_called()
        self.assertEqual(len(actions), 1)
        self.assertIn('all streams OFF', actions[0].msg)
        self.assertFalse(hasattr(actions[0], 'actions'))

    def test_sdk_rejection_propagates_instead_of_returning_a_driver(self):
        with loaded_launch() as launch, patch.object(launch, 'load', return_value=deepcopy(DEFAULTS)), \
                patch.object(launch.probe, 'validate', side_effect=ValueError('unsupported requested stream')), \
                self.assertRaisesRegex(ValueError, 'unsupported'):
            launch.start_camera(self.context())


if __name__ == '__main__':
    unittest.main()
