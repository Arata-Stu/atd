"""Layout persistence and static-TF apply evidence, without ROS or hardware."""
import copy
from concurrent.futures import ThreadPoolExecutor
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from atd_web_bridge.core import Cache, VehicleProfileStore
from atd_web_bridge.rpm_calibration import RpmCalibration
from atd_localization.rpm_calibration import load_calibration


def fake_node_module():
    spec = importlib.util.spec_from_file_location('vehicle_fake_ros', Path(__file__).with_name('test_propo_routes.py'))
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    return helper.load_bridge_module()


class VehicleRoutesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = fake_node_module()

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.node = object.__new__(self.module.BridgeNode)
        self.node.cache = Cache()
        self.node.identity = {'instance_id': 'vehicle-target'}
        self.node.operation_lock = threading.RLock()
        self.node.observation_lock = threading.Lock()
        self.node.vehicle_profiles = VehicleProfileStore(Path(directory.name) / 'layout.yaml')
        self.profile = self.node.vehicle_profiles.read()['profile']
        self.profile['dimensions']['wheelbase'] = {'value_m': .257, 'source': 'manual'}

    def dispatch(self, path, method='GET', body=None):
        return self.node.dispatch(path, method, {'instance_id': 'vehicle-target', **(body or {})})

    def test_ftg_tuning_keeps_trial_and_disk_separate_from_control(self):
        # fake_node_module が読み込んだインスタンスを直接差し替え、実車設定への保存を防ぐ。
        ftg_tuning = self.module.ftg_tuning
        current = [55, 55, 350, 21, 35]
        draft = [30, 55, 150, 41, 20]
        node = self.node
        node.identity['environment'] = 'jetson'
        node.settings = {'ftg_tuning': True}
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 100
        node.ftg_status = Mock(return_value={'current': {'tuning': current}})
        node.parameters = Mock(return_value={'items': [{'value': current}]})
        node.apply_parameters = Mock(return_value={'applied': True})

        def run(op, **changes):
            return self.dispatch('/live/ftg-tuning', 'POST',
                                 {'operation': op, 'current': current, 'draft': draft, **changes})

        path = node.vehicle_profiles.path.with_name('ftg_tuning.yaml')
        with patch.object(ftg_tuning, 'PATH', path):
            for override in ({'instance_id': 'old'}, {'current': draft}, {'draft': [0]*5},
                             {'draft': [55, 55, 350, 22, 35]}, {'throttle': 1}):
                with self.assertRaises(ValueError):
                    run('apply', **override)
            with self.assertRaises(ValueError):
                run('save')
            with self.assertRaises(ValueError):
                self.dispatch('/live/parameters', 'POST', {'node': '/depth_ftg', 'values': {'ftg_tuning': draft}})
            node.apply_parameters.assert_not_called()
            run('compare')
            trial = node.apply_parameters.call_args.args[1]
            self.assertEqual(set(trial), {'ftg_compare'})
            self.assertEqual(trial['ftg_compare'][:5], draft)
            run('apply')
            node.apply_parameters.assert_called_with('/depth_ftg', {'ftg_tuning': draft, 'ftg_compare': []}, preset=True)
            self.assertFalse(path.exists())
            run('save', draft=current)
            self.assertEqual(run('load')['values'], current)
            self.assertEqual(node.apply_parameters.call_count, 2)
            path.write_text('side_mm: -1')
            with self.assertRaises(ValueError):
                run('load')
            node.ftg_status.return_value = None
            with self.assertRaises(ValueError):
                run('apply')

    def status(self, **changes):
        state = {'profile_valid': True, 'tf_published': True, 'profile_path': str(self.node.vehicle_profiles.path),
                 'active_profile': self.profile, 'source_age_s': .01, 'stamp': 100., 'tf_stamp': 90.,
                 'instance_id': 'static-node-1', 'published_frames': ['rear_axle', 'front_axle']}
        state.update(changes)
        self.node.cache.put('vehicle_layout_status', state)

    def save(self):
        value = self.dispatch('/vehicle/profile')
        return self.dispatch('/vehicle/profile', 'PUT', {'profile': self.profile, 'revision': value['revision']})

    def test_floor_correction_requires_same_active_camera_and_preserves_other_fields(self):
        path = '/vehicle/profile'
        self.profile['camera'] = dict(enabled=True, source='manual', translation_m=dict(x=.25, y=-.03, z=.1),
                                      rotation_rpy_rad=dict(roll=0., pitch=.01, yaw=.03))
        self.save()
        self.status()
        self.assertIsNone(self.dispatch(path)['camera_tf_instance'])
        frames = ['rear_axle', 'front_axle', 'camera_link']
        self.status(published_frames=frames)
        base = self.dispatch(path)
        self.assertEqual(base['camera_tf_instance'], 'static-node-1')
        patch = dict(z=.095, roll=.01, pitch=-.02)
        body = dict(camera_tf_instance=base['camera_tf_instance'], revision=base['revision'], floor_correction=patch)
        for invalid in [dict(instance_id='other'), dict(revision='old'), dict(camera_tf_instance='other'),
                        dict(floor_correction={**patch, 'yaw': .1}), dict(floor_correction={**patch, 'z': None}),
                        dict(profile=self.profile)]:
            with self.assertRaises(ValueError):
                self.dispatch(path, 'PUT', {**body, **invalid})
        for changes in [dict(source_age_s=90.), dict(profile_path='/other'), dict(tf_published=False),
                        dict(instance_id='restarted'), dict(published_frames=[])]:
            self.status(**{'published_frames': frames, **changes})
            with self.assertRaises(ValueError):
                self.dispatch(path, 'PUT', body)
        self.status(published_frames=frames)
        self.assertEqual(self.dispatch(path)['profile'], self.profile)
        result = self.dispatch(path, 'PUT', body)
        self.assertTrue(result['pending_restart'])
        self.assertEqual(result['active_profile'], self.profile)
        expected = copy.deepcopy(self.profile)
        expected['camera']['translation_m']['z'] = .095
        expected['camera']['rotation_rpy_rad'].update(roll=.01, pitch=-.02)
        self.assertEqual(result['profile'], expected)
        with self.assertRaises(ValueError):
            self.dispatch(path, 'PUT', {**body, 'revision': result['revision']})
        self.status(published_frames=frames, instance_id='new', active_profile=expected)
        self.assertTrue(self.dispatch(path)['applied'])

    def test_setup_progress_reads_only_configured_files_on_jetson(self):
        root = self.node.vehicle_profiles.path.parent
        self.node.identity['environment'] = 'jetson'
        self.node.settings = dict(vehicle_profile_path=str(root / 'my-layout.yaml'),
                                  auto_calibration_path=str(root / 'my-auto.yaml'), feedforward_path=str(root / 'my-ff.json'))
        result = self.dispatch('/setup/progress')
        self.assertTrue(all(step['state'] == 'pending' for step in result['steps']))
        self.assertCountEqual([p.name for p in root.iterdir()], [])
        self.assertTrue(all(any(path in step['detail'] for step in result['steps']) for path in self.node.settings.values()))
        with self.assertRaises(ValueError):
            self.dispatch('/setup/progress', 'POST')
        self.node.identity['environment'] = 'gazebo'
        with self.assertRaisesRegex(ValueError, 'Gazebo'):
            self.dispatch('/setup/progress')

    def drive_target(self):
        root = self.node.vehicle_profiles.path.parent.resolve()
        auto, ff = root / 'setup/custom.yaml', root / 'control/selected.json'
        self.node.settings = dict(auto_calibration_path=str(auto), feedforward_path=str(ff),
                                  speed_control_topic='/speed', auto_drive_topic='/auto', ftg_preview_topic='/ftg')
        self.node.get_node_names_and_namespaces = Mock(return_value=[])
        self.node.count_publishers = Mock(return_value=0)
        text = ('schema: atd.auto_drive.v1\nsteering:\n'
                '  - {angle_deg: -12, servo_us: 1800}\n  - {angle_deg: 0, servo_us: 1516}\n'
                '  - {angle_deg: 12, servo_us: 1200}\nbrake_level: 0.2\nbrake_hold_s: 0.4\n')
        table = dict(schema='atd.throttle_feedforward.v2', usable=True, input_unit='m/s',
                     output_unit='normalized_throttle', interpolation='linear', extrapolation='none',
                     direction='decreasing', run_id='measured', proposal_sha256='b' * 64,
                     speed_min_mps=.3, speed_max_mps=1.5,
                     points=[dict(speed_mps=.3, throttle_raw=900, throttle=.11),
                             dict(speed_mps=1.5, throttle_raw=800, throttle=.23)])
        return auto, ff, dict(yaml=text, table=table)

    def test_drive_pair_selects_only_configured_paths_and_backs_up_both_before_replacing(self):
        route = '/vehicle/drive-files'
        auto, ff, body = self.drive_target()
        initial = self.dispatch(route)
        self.assertFalse(auto.parent.exists() or ff.parent.exists())
        self.assertFalse(initial['yaml_present'] or initial['ff_present'])
        self.assertRegex(initial['revision'], '^[0-9a-f]{64}$')
        body['revision'] = initial['revision']
        result = self.dispatch(route, 'POST', body)
        self.assertTrue(result['saved'])
        self.assertEqual(auto.read_text(), body['yaml'])
        self.assertEqual(json.loads(ff.read_text()), body['table'])
        self.assertEqual(result['proposal_sha256'], body['table']['proposal_sha256'])
        self.assertEqual(self.dispatch(route), dict(revision=result['revision'], yaml_present=True, ff_present=True,
                                                    run_id='measured', proposal_sha256='b' * 64))
        with self.assertRaisesRegex(ValueError, '変更'):
            self.dispatch(route, 'POST', body)
        before = auto.read_bytes(), ff.read_bytes()
        body.update(revision=result['revision'], yaml=body['yaml'].replace('1516', '1520'))
        body['table'].update(run_id='again', proposal_sha256='a' * 64)
        updated = self.dispatch(route, 'POST', body)
        self.assertNotEqual(updated['revision'], result['revision'])
        self.assertEqual(self.dispatch(route)['run_id'], 'again')
        backups = [next(p.parent.glob(f'.{p.name}.*.bak')) for p in (auto, ff)]
        self.assertEqual(backups[0].suffixes[-2], backups[1].suffixes[-2])
        self.assertEqual(tuple(b.read_bytes() for b in backups), before)
        # An identical retry with the current revision is a no-op.
        self.dispatch(route, 'POST', dict(body, revision=updated['revision']))
        self.assertEqual(len(list(auto.parent.glob('*.bak'))), 1)

    def test_drive_pair_blocks_live_consumers_and_changed_bridge(self):
        route = '/vehicle/drive-files'
        auto, ff, body = self.drive_target()
        body['revision'] = self.dispatch(route)['revision']
        for patch_body in (dict(instance_id='other'), dict(path='/some/other/path')):
            with self.assertRaises(ValueError):
                self.dispatch(route, 'POST', dict(body, **patch_body))
        for name in ('atd_auto_drive', 'atd_speed_control', 'atd_ftg_drive', 'depth_ftg'):
            self.node.get_node_names_and_namespaces.return_value = [(name, '/ns')]
            with self.assertRaisesRegex(ValueError, 'input'):
                self.dispatch(route, 'POST', body)
        self.node.get_node_names_and_namespaces.return_value = []
        for topic in ('/ftg', '/speed', '/auto'):
            self.node.count_publishers.side_effect = lambda name: int(topic == name)
            with self.assertRaisesRegex(ValueError, 'input'):
                self.dispatch(route, 'POST', body)
        self.node.identity['environment'] = 'gazebo'
        with self.assertRaisesRegex(ValueError, 'Gazebo'):
            self.dispatch(route, 'POST', body)
        self.assertFalse(auto.parent.exists() or ff.parent.exists())

    def test_drive_pair_serializes_competing_bridge_instances_and_rechecks_graph(self):
        route = '/vehicle/drive-files'
        auto, ff, body = self.drive_target()
        body['revision'] = self.dispatch(route)['revision']
        self.node.get_node_names_and_namespaces.side_effect = [[], [('atd_auto_drive', '/')]]
        with self.assertRaisesRegex(ValueError, 'input'):
            self.dispatch(route, 'POST', body)
        self.assertFalse(auto.exists() or ff.exists())
        self.node.get_node_names_and_namespaces.side_effect = None
        other = copy.copy(self.node)
        other.operation_lock = threading.RLock()
        other.identity = dict(instance_id='other')
        barrier = threading.Barrier(2)

        def submit(node, run, center):
            data = dict(body, instance_id=node.identity['instance_id'], yaml=body['yaml'].replace('1516', center),
                        table=dict(body['table'], run_id=run))
            barrier.wait(timeout=2)
            try:
                node.dispatch(route, 'POST', data)
            except ValueError as error:
                self.assertIn('変更', str(error))
                return None
            return data

        with ThreadPoolExecutor(max_workers=2) as executor:
            attempts = [executor.submit(submit, self.node, 'first', '1516'),
                        executor.submit(submit, other, 'second', '1520')]
            successful = [attempt.result(timeout=5) for attempt in attempts]
        self.assertEqual(successful.count(None), 1)
        winner = successful[0] or successful[1]
        self.assertEqual(auto.read_text(), winner['yaml'])
        self.assertEqual(json.loads(ff.read_text()), winner['table'])

    def test_drive_pair_validates_both_schemas_and_raw_coverage(self):
        route = '/vehicle/drive-files'
        auto, ff, body = self.drive_target()
        body['revision'] = self.dispatch(route)['revision']
        for text in ('[]', '[bad YAML', 'schema: atd.auto_drive.v1', body['yaml'] + 'brake_level: .35\n'):
            with self.assertRaises(ValueError):
                self.dispatch(route, 'POST', dict(body, yaml=text))
        for change in (dict(usable=False), dict(proposal_sha256='bad'), dict(speed_max_mps=3.0)):
            with self.assertRaises(ValueError):
                self.dispatch(route, 'POST', dict(body, table=dict(body['table'], **change)))
        body['table'].update(schema='atd.throttle_feedforward.v1', output_unit='sbus_raw_ch2')
        for point in body['table']['points']:
            point.pop('throttle')
        raw = 'forward_throttle:\n  - {ch2_raw: 800, esc_us: 1300}\n  - {ch2_raw: 992, esc_us: 1500}\n'
        for curve in ('', raw.replace('800', '950'), raw.replace('1300', '1500').replace('992, esc_us: 1500', '992, esc_us: 1300')):
            with self.assertRaises(ValueError):
                self.dispatch(route, 'POST', dict(body, yaml=body['yaml'] + curve))
        self.assertFalse(auto.exists() or ff.exists())
        self.assertTrue(self.dispatch(route, 'POST', dict(body, yaml=body['yaml'] + raw))['saved'])

    def test_drive_pair_rolls_back_second_replace_failure_even_on_first_install(self):
        route = '/vehicle/drive-files'
        auto, ff, body = self.drive_target()
        replace = os.replace

        def fail_second(source, dest):
            if dest == ff:
                raise OSError('simulated write error')
            return replace(source, dest)

        for old_count in (0, 1, 2):
            for path in (auto, ff)[:old_count]:
                path.write_bytes(b'invalid old file')
            initial = self.dispatch(route)
            with patch('atd_web_bridge.drive_files.os.replace', side_effect=fail_second):
                with self.assertRaisesRegex(OSError, 'simulated'):
                    self.dispatch(route, 'POST', dict(body, revision=initial['revision']))
            self.assertEqual(self.dispatch(route), initial)
            self.assertFalse(list(auto.parent.parent.rglob('*.tmp')))
        other = auto.parent / 'unrelated'
        other.write_bytes(b'keep')
        auto.unlink()
        auto.symlink_to(other)
        with self.assertRaises(ValueError):
            self.dispatch(route, 'POST', dict(body, revision=initial['revision']))
        self.assertEqual(other.read_bytes(), b'keep')

    def test_capture_rpm_rejects_stale_or_reconnected_pico_and_saves_measurement(self):
        path = self.node.vehicle_profiles.path.with_name('rpm.json')
        self.node.rpm_calibration = RpmCalibration(path)
        self.node.observation_gid = Mock(return_value='expected')
        route = '/vehicle/rpm-calibration'

        def sample(stamp, edges, session='pico-start', stale=False, seen=True):
            telemetry = dict(serial='001', instance_id=session, board_us=stamp, rpm_edges=edges,
                             rpm_seen=seen, age_s=.01, stale=stale, channels=[992] * 16)
            self.node.cache.put('pico_status', dict(serial='001', instance_id=session, telemetry=telemetry,
                                                     connected=True, streaming=True, publisher_gid='expected'))

        self.assertIsNone(self.dispatch(route)['saved'])
        self.assertIsNone(self.dispatch(route)['current'])
        with self.assertRaisesRegex(ValueError, 'テレメトリ'):
            self.dispatch(route, 'POST', dict(action='start'))
        sample(10, 2**32 - 20)
        started = self.dispatch(route, 'POST', dict(action='start'))['measurement']
        identity = dict(measurement_id=started['id'])
        sample(11, started['start_edges'])
        self.assertEqual(self.dispatch(route)['current'],
                         {'pico_serial': '001', 'edges': started['start_edges'], 'rpm_seen': True, 'same_session': True})
        with self.assertRaisesRegex(ValueError, '増えていません'):
            self.dispatch(route, 'POST', dict(action='finish', **identity))
        self.assertIsNone(self.dispatch(route)['measurement']['end_edges'])
        for session, stale, message in [('pico-start', True, 'テレメトリ'), ('reset', False, '同じ Pico')]:
            sample(20, 580, session, stale)
            current = self.dispatch(route)['current']
            if stale:
                self.assertIsNone(current)
            else:
                self.assertFalse(current['same_session'])
            with self.assertRaisesRegex(ValueError, message):
                self.dispatch(route, 'POST', dict(action='finish', **identity))
        sample(20, 580)
        result = self.dispatch(route, 'POST', dict(action='finish', **identity))
        self.assertEqual(result['measurement']['pulses'], 600)
        with self.assertRaisesRegex(ValueError, '実測距離'):
            self.dispatch(route, 'POST', dict(action='save', distance_m=0, **identity))
        self.assertFalse(path.exists())
        saved = self.dispatch(route, 'POST', dict(action='save', distance_m=5., **identity))['saved']
        self.assertEqual(saved['rpm_pulses_per_meter'], 120.)
        self.assertEqual(load_calibration(path), saved)
        self.assertEqual(RpmCalibration(path).status()['saved'], saved)
        self.assertFalse(self.node.vehicle_profiles.path.exists())

        sample(30, 0, 'new-board', seen=False)
        self.assertEqual(self.dispatch(route)['current'],
                         {'pico_serial': '001', 'edges': 0, 'rpm_seen': False, 'same_session': False})

    def test_node_missing_can_save_but_never_claim_applied(self):
        initial = self.dispatch('/vehicle/profile')
        self.assertFalse(initial['saved'])
        self.assertFalse(initial['pending_restart'])
        self.assertEqual(initial['cad_reference']['axis_extent_m'], {'x': .12, 'y': .2105, 'z': .0192})
        self.assertNotIn('cad_reference', initial['profile'])
        self.assertIsNone(initial['profile']['dimensions']['body_length']['value_m'])
        self.assertIsNone(self.dispatch('/vehicle/status')['status'])
        saved = self.save()
        self.assertTrue(saved['saved'] and saved['pending_restart'])
        self.assertFalse(saved['applied'])
        self.assertIsNone(saved['active_profile'])

    def test_apply_requires_fresh_published_tf_matching_path_and_profile(self):
        self.save()
        for changes in ({'tf_published': False}, {'profile_valid': False},
                        {'profile_path': '/other/layout.yaml'}, {'source_age_s': 5},
                        {'source_age_s': None}, {'active_profile': {}},
                        {'active_profile': {**self.profile, 'version': 2}}):
            with self.subTest(changes=changes):
                self.status(**changes)
                result = self.dispatch('/vehicle/profile')
                self.assertFalse(result['applied'])
                self.assertTrue(result['pending_restart'])
        self.status()
        self.assertTrue(self.dispatch('/vehicle/profile')['applied'])
        self.assertTrue(self.dispatch('/vehicle/status')['ready'])
        self.profile['dimensions']['wheelbase']['value_m'] = .26
        changed = self.save()
        self.assertTrue(changed['pending_restart'])
        self.assertFalse(changed['applied'])
        self.assertEqual(changed['active_profile']['dimensions']['wheelbase']['value_m'], .257)

    def test_revision_identity_strict_validation_and_no_live_apply_routes(self):
        self.save()
        with self.assertRaisesRegex(ValueError, '変更'):
            self.dispatch('/vehicle/profile', 'PUT', {'profile': self.profile, 'revision': 'old'})
        with self.assertRaisesRegex(ValueError, '接続先'):
            self.node.dispatch('/vehicle/profile', 'PUT', {'profile': self.profile, 'revision': 'old'})
        before = self.node.vehicle_profiles.path.read_bytes()
        bad = copy.deepcopy(self.profile)
        bad['camera']['enabled'] = True
        with self.assertRaises(ValueError):
            self.dispatch('/vehicle/profile', 'PUT', {'profile': bad, 'revision': self.dispatch('/vehicle/profile')['revision']})
        self.assertEqual(self.node.vehicle_profiles.path.read_bytes(), before)
        for endpoint in ('apply', 'reload', 'restart', 'drive'):
            with self.subTest(endpoint=endpoint), self.assertRaisesRegex(ValueError, 'Unsupported'):
                self.dispatch('/vehicle/' + endpoint, 'POST')

    def test_source_age_and_stamp_are_preserved_across_cache_reads(self):
        with patch('atd_web_bridge.core.time.monotonic', return_value=10):
            self.status(source_age_s=1.5)
        with patch('atd_web_bridge.core.time.monotonic', return_value=11.2):
            result = self.dispatch('/vehicle/status')
        self.assertAlmostEqual(result['status']['age_s'], 2.7)
        self.assertEqual(result['status']['stamp'], 100.)
        self.assertEqual(result['status']['tf_stamp'], 90.)
        self.assertTrue(result['status']['stale'])
        self.assertFalse(result['ready'])

    def test_status_callback_does_not_renew_frozen_source_stamp(self):
        import yaml
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=200_000_000_000))
        self.node.get_logger = lambda: Mock()
        self.node.vehicle_status(SimpleNamespace(data=yaml.safe_dump({'profile_valid': True, 'tf_published': True, 'stamp': 190.})))
        result = self.dispatch('/vehicle/status')
        self.assertGreaterEqual(result['status']['age_s'], 10)
        self.assertFalse(result['ready'])

    def test_future_invalid_stamp_and_status_timeout_never_apply(self):
        import yaml
        self.save()
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=200_000_000_000))
        self.node.get_logger = lambda: Mock()
        for stamp in (201., float('nan'), 10**400):
            with self.subTest(stamp=stamp):
                self.node.cache.invalidate('vehicle_layout_status')
                self.node.vehicle_status(SimpleNamespace(data=yaml.safe_dump({
                    'profile_valid': True, 'tf_published': True, 'stamp': stamp,
                    'profile_path': str(self.node.vehicle_profiles.path), 'active_profile': self.profile})))
                self.assertFalse(self.dispatch('/vehicle/profile')['applied'])
                self.assertFalse(self.dispatch('/vehicle/status')['ready'])
        with patch('atd_web_bridge.core.time.monotonic', return_value=10):
            self.status()
        with patch('atd_web_bridge.core.time.monotonic', return_value=13):
            self.assertFalse(self.dispatch('/vehicle/profile')['applied'])
            self.assertTrue(self.dispatch('/vehicle/status')['status']['stale'])


if __name__ == '__main__':
    unittest.main()
