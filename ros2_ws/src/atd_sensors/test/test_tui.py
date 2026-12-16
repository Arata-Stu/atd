from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from atd_sensors import tui
from atd_sensors.profile import DEFAULTS, load
from test_profile import device


class TuiTests(unittest.TestCase):
    def test_numeric_picker_and_cancel_without_fzf(self):
        with patch('shutil.which', return_value=None), patch('sys.stdin', io.StringIO('2\n')):
            self.assertEqual(tui.choose('mode', [('off', 'OFF'), ('on', 'ON')]), 'on')
        with patch('shutil.which', return_value=None), patch('sys.stdin', io.StringIO('\n')), self.assertRaises(tui.Cancelled):
            tui.choose('mode', [('off', 'OFF')])

    def test_fzf_output_is_whitelisted(self):
        class Result:
            returncode = 0
            stdout = '$(touch forbidden)\tlabel\n'
        with patch('shutil.which', return_value='/fake/fzf'), patch('subprocess.run', return_value=Result()), \
                self.assertRaises(ValueError):
            tui.choose('mode', [('off', 'OFF')])

    def test_modes_are_sdk_derived_and_off_is_always_possible(self):
        settings = deepcopy(DEFAULTS)
        hardware = device()
        hardware['profiles'] = [value for value in hardware['profiles'] if value['stream'] != 'depth']
        with patch('atd_sensors.tui.choose', return_value='off') as choose:
            tui.edit_stream(settings, hardware, 'depth')
        self.assertEqual(choose.call_args.args[1], [('off', 'OFF')])
        self.assertFalse(settings['streams']['depth']['enabled'])

    def test_infra_intersection_requires_both_enabled_sides(self):
        hardware = device()
        hardware['profiles'].append({'stream': 'infra1', 'format': 'Y8', 'width': 848, 'height': 480, 'fps': 60})
        settings = deepcopy(DEFAULTS)
        self.assertNotIn((848, 480, 60), tui.infrared_modes(settings, hardware))
        settings['streams']['infra2']['enabled'] = False
        self.assertIn((848, 480, 60), tui.infrared_modes(settings, hardware))

    def test_consumed_camera_overrides_do_not_undo_saved_tui_edits(self):
        literal = 'profile:=$(touch /must-not-run)'
        result = tui.launch_arguments(['enable_depth:=true', 'camera_serial:=123456', literal,
                                       'vehicle_profile:=/path with spaces/layout.yaml'], Path('/tmp/d455.yaml'))
        self.assertEqual(result, [literal, 'vehicle_profile:=/path with spaces/layout.yaml',
                                  'camera_config:=/tmp/d455.yaml'])

    def test_dry_run_uses_no_sdk_or_ros_and_writes_no_settings(self):
        output = io.StringIO()
        with patch('atd_sensors.tui.probe.devices') as query, patch('atd_sensors.tui.save') as save, \
                patch('sys.stdout', output):
            self.assertEqual(tui.main(['--dry-run', '--', 'enable_depth:=true']), 0)
        query.assert_not_called()
        save.assert_not_called()
        self.assertIn('未照会', output.getvalue())
        self.assertIn('"depth"', output.getvalue())

    def test_save_and_launch_runs_validation_first_and_preserves_literal_other_args(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'camera settings.yaml'
            with patch('sys.stdin.isatty', return_value=True), patch('sys.stdout.isatty', return_value=True), \
                    patch('atd_sensors.tui.probe.devices', return_value=[device()]), \
                    patch('atd_sensors.tui.choose', side_effect=lambda _title, options: options[0][0]), \
                    patch('atd_sensors.tui.load', return_value=deepcopy(DEFAULTS)), \
                    patch('atd_sensors.tui.probe.validate', side_effect=lambda value, _: value) as validate, \
                    patch('os.execvp', side_effect=SystemExit(0)) as execute, self.assertRaises(SystemExit):
                tui.main(['--bringup-profile', 'manual', '--', f'camera_config:={path}',
                          'profile:=$(touch /never)', 'enable_depth:=true', 'recording_profile:=inputs'])
            validate.assert_called_once()
            self.assertTrue(load(path)['streams']['depth']['enabled'])
            command = execute.call_args.args[1]
            self.assertEqual(command[:4], ['ros2', 'launch', 'atd_bringup', 'manual.launch.py'])
            self.assertIn('profile:=$(touch /never)', command)
            self.assertIn('recording_profile:=inputs', command)
            self.assertNotIn('enable_depth:=true', command)

    def test_manual_emitter_replaces_forwarded_value_for_one_launch(self):
        for mode in ('true', 'false', 'alternating'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temp:
                path = Path(temp) / 'camera.yaml'
                tui.save(path, deepcopy(DEFAULTS))
                with patch('sys.stdin.isatty', return_value=True), patch('sys.stdout.isatty', return_value=True), \
                        patch.object(tui.probe, 'devices', return_value=[device()]), \
                        patch.object(tui, 'choose', side_effect=['camera_emitter', mode, 'start']) as choose, \
                        patch.object(tui.probe, 'validate', side_effect=lambda value, _: value), \
                        patch('os.execvp', side_effect=SystemExit(0)) as execute, self.assertRaises(SystemExit):
                    tui.main(['--bringup-profile', 'manual', '--', f'camera_config:={path}', 'camera_emitter:=false'])
                self.assertIn(mode, dict(choose.call_args_list[1].args[1]))
                self.assertEqual([arg for arg in execute.call_args.args[1] if arg.startswith('camera_emitter:=')],
                                 [f'camera_emitter:={mode}'])
                self.assertNotIn('emitter', path.read_text())

    def test_manual_recording_menu_overrides_launch_arguments_without_changing_camera_settings(self):
        installed = Path(tui.__file__).resolve().parents[2] / 'atd_recording'
        packages = SimpleNamespace(get_package_share_directory=lambda _: str(installed),
                                   PackageNotFoundError=LookupError)
        custom = '/tmp/custom recording.yaml'
        configurations = {
            'stereo_calib': {'recording_profile': 'stereo_calib'},
            'stereo_rgb_calib': {'recording_profile': 'stereo_rgb_calib'},
            'calibration': {'recording_profile': 'calibration'},
            'experiment_full': {'recording_profile': 'mapping',
                                'recording_config': str(installed / 'config/experiment_full.yaml')},
            'custom': {'recording_profile': 'inputs', 'recording_config': custom},
        }
        for selection, expected in configurations.items():
            with self.subTest(selection=selection), tempfile.TemporaryDirectory() as temp:
                path = Path(temp) / 'd455.yaml'
                with patch('sys.stdin.isatty', return_value=True), patch('sys.stdout.isatty', return_value=True), \
                        patch.object(tui.probe, 'devices', return_value=[device()]), \
                        patch.object(tui, 'choose', side_effect=['recording_profile', selection, 'start']) as choose, \
                        patch.object(tui, 'load', return_value=deepcopy(DEFAULTS)), \
                        patch.object(tui.probe, 'validate', side_effect=lambda value, _: value), \
                        patch.dict('sys.modules', {'ament_index_python.packages': packages}), \
                        patch('os.execvp', side_effect=SystemExit(0)) as execute, self.assertRaises(SystemExit):
                    tui.main(['--bringup-profile', 'manual', '--', f'camera_config:={path}',
                              'recording_profile:=inputs', f'recording_config:={custom}',
                              'recording_max_cache_bytes:=268435456'])
                first_menu, profile_menu, last_menu = [call.args[1] for call in choose.call_args_list]
                self.assertIn(custom, dict(first_menu)['recording_profile'])
                self.assertEqual(set(dict(profile_menu)), {'mapping', 'calibration', 'inputs', 'experiment_full', 'custom',
                                                            'stereo_calib', 'stereo_rgb_calib'})
                self.assertIn(dict(profile_menu)[selection], dict(last_menu)['recording_profile'])
                arguments = execute.call_args.args[1][4:]
                self.assertEqual(len(arguments), len(expected) + 2)
                self.assertEqual(tui.launch_values(arguments), {
                    **expected, 'recording_max_cache_bytes': '268435456', 'camera_config': str(path)})
                self.assertEqual(load(path)['streams'], DEFAULTS['streams'])

    def test_camera_calibration_missing_required_stream_returns_to_menu(self):
        for profile, stream in [('stereo_calib', 'infra2'), ('stereo_rgb_calib', 'color')]:
            settings = deepcopy(DEFAULTS)
            settings['streams'][stream]['enabled'] = False
            with patch('sys.stdin.isatty', return_value=True), patch('sys.stdout.isatty', return_value=True), \
                    patch.object(tui.probe, 'devices', return_value=[device()]), \
                    patch.object(tui, 'load', return_value=settings), patch.object(tui, 'save') as save, \
                    patch.object(tui, 'choose', side_effect=['recording_profile', profile, 'start', 'quit']):
                self.assertEqual(tui.main(['--bringup-profile', 'manual']), 0)
                save.assert_not_called()

    def test_recording_menu_hidden_for_camera_only_and_disabled_recording(self):
        for arguments in (['--bringup-profile', 'd455'],
                          ['--bringup-profile', 'manual', '--', 'recording:=false']):
            with self.subTest(arguments=arguments), patch('sys.stdin.isatty', return_value=True), \
                    patch('sys.stdout.isatty', return_value=True), \
                    patch.object(tui.probe, 'devices', return_value=[device()]), \
                    patch.object(tui, 'load', return_value=deepcopy(DEFAULTS)), \
                    patch.object(tui, 'choose', return_value='quit') as choose:
                self.assertEqual(tui.main(arguments), 0)
                self.assertNotIn('recording_profile', dict(choose.call_args.args[1]))


if __name__ == '__main__':
    unittest.main()
