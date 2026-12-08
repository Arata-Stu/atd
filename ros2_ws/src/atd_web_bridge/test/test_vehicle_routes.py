"""Layout persistence and static-TF apply evidence, without ROS or hardware."""
import copy
import importlib.util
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

    def status(self, **changes):
        state = {'profile_valid': True, 'tf_published': True, 'profile_path': str(self.node.vehicle_profiles.path),
                 'active_profile': self.profile, 'source_age_s': .01, 'stamp': 100., 'tf_stamp': 90.,
                 'instance_id': 'static-node-1', 'published_frames': ['rear_axle', 'front_axle']}
        state.update(changes)
        self.node.cache.put('vehicle_layout_status', state)

    def save(self):
        value = self.dispatch('/vehicle/profile')
        return self.dispatch('/vehicle/profile', 'PUT', {'profile': self.profile, 'revision': value['revision']})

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
