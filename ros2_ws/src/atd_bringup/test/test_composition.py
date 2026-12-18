from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import runpy
import sys
from tempfile import TemporaryDirectory
import types
import unittest
from unittest.mock import patch


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.__dict__.update(kwargs)


class Description:
    def __init__(self, entities):
        self.entities = entities


class Shutdown(Action):
    pass


class Configuration:
    def __init__(self, name, default=None):
        self.name = name
        self.default = default

    def perform(self, context):
        return context[self.name] if self.default is None else context.get(self.name, self.default)


@contextmanager
def fake_launch():
    def module(name, **members):
        value = types.ModuleType(name)
        value.__dict__.update(members)
        return value
    modules = {
        'ament_index_python': module('ament_index_python'),
        'ament_index_python.packages': module('ament_index_python.packages',
            get_package_share_directory=lambda name: '/share/' + name),
        'launch': module('launch', LaunchDescription=Description),
        'launch.actions': module('launch.actions', DeclareLaunchArgument=Action,
                                 GroupAction=Action, IncludeLaunchDescription=Action, LogInfo=Action,
                                 OpaqueFunction=Action, SetLaunchConfiguration=Action, SetEnvironmentVariable=Action, Shutdown=Shutdown),
        'launch.conditions': module('launch.conditions', IfCondition=Action),
        'launch.launch_description_sources': module('launch.launch_description_sources',
                                                    PythonLaunchDescriptionSource=Action),
        'launch.substitutions': module('launch.substitutions', AndSubstitution=Action, LaunchConfiguration=Configuration),
        'launch_ros.actions': module('launch_ros.actions', Node=Action, ComposableNodeContainer=Action,
                                     LoadComposableNodes=Action),
        'launch_ros.descriptions': module('launch_ros.descriptions', ComposableNode=Action),
        'launch_ros.parameter_descriptions': module('launch_ros.parameter_descriptions', ParameterValue=Action),
    }
    with patch.dict(sys.modules, modules):
        yield


class CompositionTests(unittest.TestCase):
    def generate(self, manual):
        from atd_bringup.launching import description
        with fake_launch():
            entities = description(manual).entities
            defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            return [action for e in entities for action in (
                e.function(dict(defaults, rpm_calibration_path='')) if hasattr(e, 'function') else [e])]

    def groups(self, manual):
        return [value for value in self.generate(manual) if hasattr(value, 'actions')]

    def test_monitor_is_optional_and_environment_precedes_all_components(self):
        from atd_bringup.launching import description
        with fake_launch():
            entities = description(manual=True).entities
            context = {a.args[0]: a.default_value for a in entities if hasattr(a, 'default_value')}
            setup = next(a for a in entities if hasattr(a, 'function'))
            self.assertEqual(setup.function(context), [])
            for mode in ('light', 'diagnostic', 'trace'):
                config = Path(__file__).resolve().parents[1] / 'config/monitoring.yaml'
                actions = setup.function(dict(context, monitoring=mode, monitoring_config=str(config)))
                env = dict(a.args for a in actions[:-1])
                self.assertEqual(env['ATD_MONITORING'], mode)
                self.assertRegex(env['ATD_MONITORING_SESSION'],
                                 rf'^[0-9]{{4}}-[0-9]{{2}}-[0-9]{{2}}_[0-9]{{2}}-[0-9]{{2}}-[0-9]{{2}}_manual_{mode}_[a-f0-9]{{12}}$')
                self.assertEqual(actions[-1].executable, 'communication_monitor')
                self.assertFalse(hasattr(actions[-1], 'on_exit'))
                self.assertEqual(actions[-1].arguments[0], 'manual')
            self.assertTrue(all(hasattr(a, 'default_value') for a in entities[:entities.index(setup)]))

    def test_vslam_camera_only_and_optional_output_metrics(self):
        path = Path(__file__).resolve().parents[1] / 'launch/vslam.launch.py'
        with fake_launch():
            module = runpy.run_path(str(path))
            entities = module['generate_launch_description']().entities
            defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            self.assertNotIn('map_id', defaults)
            self.assertEqual(defaults['tracking'], 'vo')
            self.assertEqual(defaults['infra_profile'], '640x480x30')
            for mode, monitor in [('vo', 'off'), ('vio', 'light'), ('vo', 'diagnostic')]:
                context = dict(defaults, tracking=mode, monitoring=monitor)
                container, camera, bridge = module['setup'](context)
                tracker, *observers = container.composable_node_descriptions
                params = tracker.parameters[0]
                self.assertEqual(params['base_frame'], 'camera_link')
                self.assertFalse(params['enable_localization_n_mapping'])
                self.assertFalse(params['publish_map_to_odom_tf'])
                self.assertFalse(params['override_publishing_stamp'])
                self.assertEqual(params['tracking_mode'], int(mode == 'vio'))
                self.assertEqual(params['imu_frame'], 'camera_imu_optical_frame')
                self.assertEqual([o.plugin for o in observers],
                                 [] if monitor == 'off' else ['atd_localization::VslamMetrics'])
                for node in container.composable_node_descriptions:
                    self.assertTrue(node.extra_arguments[0]['use_intra_process_comms'])
                config = dict(camera.actions[0].launch_arguments)
                self.assertEqual(config['target_container'], '/' + container.name)
                self.assertEqual(config['unite_imu_method'], '2' if mode == 'vio' else '0')
                for key in ('enable_gyro', 'enable_accel'):
                    self.assertEqual(config[key], 'true' if mode == 'vio' else 'false')
                for key in ('enable_color', 'enable_depth', 'emitter_enabled'):
                    self.assertEqual(config[key], 'false')
                self.assertIn('bridge.launch.py', bridge.actions[0].args[0].args[0])

    def test_vslam_vehicle_tracking_without_map_or_controls(self):
        path = Path(__file__).resolve().parents[1] / 'launch/vslam.launch.py'
        with fake_launch(), patch('atd_localization.gyro_launch.gyro_environment', return_value={'ATD': 'test'}):
            launch = runpy.run_path(str(path))
            defaults = {e.args[0]: e.default_value for e in launch['generate_launch_description']().entities
                        if hasattr(e, 'default_value')}
            self.assertNotIn('fixed_map_poses', defaults)
            for mode in ('visual', 'gyro_z'):
                for ground in ('true', 'false'):
                    context = dict(defaults, tracking=mode, ground_constraint=ground, monitoring='off')
                    container, camera, vehicle, bridge = launch['setup'](context)
                    tracker, = container.composable_node_descriptions
                    params = tracker.parameters[0]
                    self.assertEqual(params['enable_ground_constraint_in_odometry'], ground == 'true')
                    self.assertNotIn('load_map_folder_path', params)
                    self.assertNotIn('fixed_map_poses', params)
                    self.assertIn('vehicle.launch.py', vehicle.actions[0].args[0].args[0])
                    self.assertEqual(dict(vehicle.actions[0].launch_arguments)['target_container'], '/' + container.name)
                    sensors = dict(camera.actions[0].launch_arguments)
                    self.assertEqual(sensors['enable_gyro'], 'true' if mode == 'gyro_z' else 'false')
                    self.assertEqual(sensors['enable_accel'], 'false')
                    self.assertEqual(sensors['unite_imu_method'], '0')
                    if mode == 'gyro_z':
                        self.assertEqual(tracker.plugin, 'atd_vo::GyroNode')
                        self.assertTrue(params['estimate_start_bias'])
                        self.assertEqual(dict(tracker.remappings)['visual_slam/imu'], '/camera/camera/gyro/sample')
                    else:
                        self.assertEqual(params['base_frame'], 'base_link')

    def test_gazebo_closed_loop_loads_saved_map_and_uses_only_simulated_actuators(self):
        path = Path(__file__).resolve().parents[1] / 'launch/gazebo_closed_loop.launch.py'
        metadata = dict(map_id='odaiba', map_sha256='a' * 64, hdmap_sha256='b' * 64)
        points = [[0., 0.], [1., 0.], [1., 1.]]
        route = dict(points=points, profile=[[i, x, y, 0., 0., 1., 0.] for i, (x, y) in enumerate(points)])
        hdmap = dict(frame='map', closed=True, lines=dict(raceline=route, centerline=route))
        with patch('atd_localization.assets.map_metadata', return_value=metadata), \
                patch('atd_localization.assets.verified_hdmap', return_value=json.dumps(hdmap).encode()), fake_launch(), \
                patch('ament_index_python.packages.get_package_share_directory',
                      side_effect=lambda name: str(path.parents[1]) if name == 'atd_bringup' else '/share/' + name):
            module = runpy.run_path(str(path))
            entities = module['generate_launch_description']().entities
            context = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            context['map_id'] = 'odaiba'
            loc, ingress, plan, node = module['setup'](context)
            self.assertEqual(ingress.target_container, '/atd_localization_container')
            source, = ingress.composable_node_descriptions
            self.assertEqual(source.plugin, 'atd_sensors::GazeboSensorIngress')
            self.assertEqual(source.extra_arguments, [{'use_intra_process_comms': True}])
            self.assertEqual([g.actions[0].args[0].args[0] for g in (loc, plan)], [
                '/share/atd_localization/launch/localization.launch.py', '/share/atd_planning/launch/planning.launch.py'])
            for group in (loc, plan):
                params = dict(group.actions[0].launch_arguments)
                self.assertEqual((params['use_sim_time'], params['simulation_freshness'], params['map_id']),
                                 ('true', 'true', 'odaiba'))
                self.assertEqual(params['allow_sparse_tf'], 'true')
            self.assertEqual(dict(loc.actions[0].launch_arguments)['visualize_landmarks'], 'false')
            self.assertEqual(context['tracking'], 'vo')
            self.assertEqual(dict(loc.actions[0].launch_arguments)['gazebo_model_speed'], 'true')
            without = module['setup'](dict(context, imu_frequency='off'))[0]
            self.assertEqual(dict(without.actions[0].launch_arguments)['gazebo_model_speed'], 'false')
            self.assertNotIn('gazebo_imu_frequency', dict(loc.actions[0].launch_arguments))
            for frequency in ('200', '400'):
                vio_loc = module['setup'](dict(context, tracking='vio', imu_frequency=frequency))[0]
                self.assertEqual(dict(vio_loc.actions[0].launch_arguments)['gazebo_imu_frequency'], frequency)
            self.assertEqual(dict(plan.actions[0].launch_arguments)['reference_line_topic'], '/atd/gazebo/reference_line')
            self.assertEqual((node.package, node.executable), ('atd_bringup', 'gazebo_control'))
            self.assertTrue(node.parameters[0]['use_sim_time'])
            self.assertEqual(node.parameters[0]['map_sha256'].args[0], metadata['map_sha256'])
            self.assertEqual(node.parameters[0]['min_lookahead_m'], .65)
            self.assertEqual(node.parameters[0]['available_lines'], ['raceline', 'centerline'])
            *_, headless, bridge = module['setup'](dict(context, web='true'))
            self.assertFalse(headless.parameters[0]['rviz'])
            self.assertEqual(bridge.parameters[0]['control_topic'], '/atd/gazebo/pursuit_status')
            allowed = json.loads(bridge.parameters[0]['parameter_allowlist_json'].args[0])
            self.assertIn('operator_paused', allowed['/atd_gazebo_control'])
            dims = dict(vehicle_length=.41, vehicle_width=.21, rear_axle_to_rear=.11, margin=.01)
            with TemporaryDirectory() as directory, patch.dict(os.environ, DISPLAY=':0'):
                scene = Path(directory) / 'scene/scene.json'
                scene.parent.mkdir()
                scene.write_text(json.dumps(dict(course_evaluation=dict(footprint=dims))))
                *_, view, gui, bridge = module['setup'](dict(context, run_dir=directory, web='true', rviz='true'))
                self.assertEqual((view.executable, gui.executable), ('gazebo_closed_loop_paths', 'rviz2'))
                self.assertEqual(json.loads(view.parameters[0]['footprint_json'].args[0]), dims)
                stream = view.parameters[0]['gt_stream_id'].args[0]
                self.assertTrue(stream and stream == bridge.parameters[0]['gazebo_gt_stream_id'].args[0])
            with TemporaryDirectory() as directory:
                folder = Path(directory)
                *_, recorder = module['setup'](dict(context, run_dir=directory))
                self.assertEqual((recorder.executable, recorder.arguments), ('gazebo_closed_loop_log', [directory]))
                self.assertEqual((folder / 'hdmap.json').read_bytes(), json.dumps(hdmap).encode())
                self.assertEqual(json.loads((folder / 'closed_loop.reference.json').read_text()),
                                 dict(metadata, line='raceline', frame='map'))
                with self.assertRaises(FileExistsError):
                    module['setup'](dict(context, run_dir=directory))
            for options, expected in ((dict(line='centerline'), .35), (dict(min_lookahead_m='.8'), .8)):
                self.assertEqual(module['setup'](dict(context, **options))[-1].parameters[0]['min_lookahead_m'], expected)
            with self.assertRaisesRegex(ValueError, 'custom'):
                module['setup'](dict(context, line='custom'))
            with patch.dict(os.environ, DISPLAY='', WAYLAND_DISPLAY=''):
                with self.assertRaisesRegex(ValueError, '画面出力先'):
                    module['setup'](dict(context, rviz='true'))
            with patch.dict(os.environ, DISPLAY=':0'):
                loc_debug, _, _, _, paths, viewer = module['setup'](dict(context, rviz='true'))
            self.assertEqual(dict(loc_debug.actions[0].launch_arguments)['visualize_landmarks'], 'true')
            self.assertEqual((paths.executable, viewer.executable), ('gazebo_closed_loop_paths', 'rviz2'))
            params, = paths.parameters
            self.assertEqual(params['line'].args[0], 'raceline')
            reference = json.loads(params['verified_reference_json'].args[0])
            self.assertEqual(reference['identity'], metadata)
            self.assertEqual(set(reference['lines']), {'raceline', 'centerline'})
            self.assertEqual(reference['lines']['raceline'], points + [points[0]])
            self.assertTrue(params['use_sim_time'] and viewer.parameters[0]['use_sim_time'])
            import yaml
            manager = yaml.safe_load(Path(viewer.arguments[1]).read_text())['Visualization Manager']
            self.assertEqual(manager['Global Options']['Fixed Frame'], 'map')
            view = manager['Views']['Current']
            self.assertEqual((view['X'], view['Y']), (.5, .5))
            topics = {d['Topic']['Value']: d['Topic'] for d in manager['Displays'] if 'Topic' in d}
            for name in ('landmarks_cloud', 'localizer_map_cloud'):
                cloud = topics.pop('/visual_slam/vis/' + name)
                self.assertEqual((cloud['Reliability Policy'], cloud['Durability Policy']), ('Best Effort', 'Volatile'))
            lookahead = next(d for d in manager['Displays'] if d['Name'] == 'Pure Pursuit lookahead')
            self.assertTrue(lookahead['Enabled'])
            self.assertEqual(lookahead['Class'], 'rviz_default_plugins/MarkerArray')
            self.assertEqual(lookahead['Topic'], topics.pop('/atd/gazebo/lookahead_markers'))
            self.assertEqual((lookahead['Topic']['Reliability Policy'], lookahead['Topic']['Durability Policy']),
                             ('Reliable', 'Volatile'))
            self.assertEqual(set(topics), {'/atd/gazebo/' + name for name in
                             ('reference_path', 'ground_truth_path', 'estimated_path', 'current_poses')})
            for topic in topics.values():
                self.assertEqual((topic['Reliability Policy'], topic['Durability Policy']), ('Reliable', 'Transient Local'))

    def test_saved_map_localization_feeds_the_gazebo_imu_only_to_vio(self):
        src = Path(__file__).resolve().parents[2]
        assets = dict(workflow=dict(base_frame='base_link', left_image='/left', right_image='/right',
                                    left_info='/li', right_info='/ri', left_frame='left_optical',
                                    right_frame='right_optical', ground_constraint=True, tf_static='/tf_static'),
                      map_id='odaiba', map_sha256='a' * 64, hdmap_sha256='b' * 64, input_shape=[1, 3, 480, 640],
                      map_root=Path('/map'), map_dir=Path('/map/cuvslam_map'),
                      model_dir=Path('/models'), config_dir=Path('/config'))
        with fake_launch(), patch('atd_localization.assets.prepare_runtime', return_value=assets), \
                patch('ament_index_python.packages.get_package_share_directory', side_effect=lambda name: src / name):
            launch = runpy.run_path(str(src / 'atd_localization/launch/localization.launch.py'))
            args = launch['generate_launch_description']().entities
            defaults = {e.args[0]: e.default_value for e in args if hasattr(e, 'default_value')}
            self.assertEqual(defaults['gazebo_imu_frequency'], '')
            self.assertEqual(defaults['tracking'], 'gyro_z')
            gyro_context = dict(defaults, map_id='odaiba')
            assets['gyro_map_limit'] = 1073
            with TemporaryDirectory() as directory, patch.dict(os.environ, ATD_PLANAR_VO_DIR=directory):
                with self.assertRaisesRegex(ValueError, 'atd dev --build'):
                    launch['setup'](gyro_context)
                plugin = Path(directory) / 'gyro_z/lib/libatd_gyro_z.so'
                plugin.parent.mkdir(parents=True)
                plugin.touch()
                with self.assertRaisesRegex(ValueError, 'atd dev --build'):
                    launch['setup'](gyro_context)
                (Path(directory) / 'build-info').write_text('tracking_options=1\n')
                _, container = launch['setup'](gyro_context)
                gyro, vgl = container.composable_node_descriptions
                self.assertEqual((gyro.package, gyro.plugin), ('atd_gyro_z', 'atd_vo::GyroNode'))
                self.assertEqual(dict(gyro.remappings)['visual_slam/imu'], '/camera/camera/gyro/sample')
                self.assertNotIn('visual_slam/imu', dict(vgl.remappings))
                self.assertTrue(gyro.parameters[0]['estimate_start_bias'])
                self.assertTrue(gyro.parameters[0]['fixed_map_poses'])
                self.assertEqual(gyro.parameters[0]['slam_correction'], 'C')
                _, legacy = launch['setup'](dict(gyro_context, slam_correction='legacy'))
                self.assertEqual(legacy.composable_node_descriptions[0].parameters[0]['slam_correction'], 'legacy')
                for mode in ('visual', 'gyro_z'):
                    options = dict(gyro_context, tracking=mode, ground_constraint='false',
                                   fixed_map_poses='false' if mode == 'gyro_z' else '')
                    _, configured = launch['setup'](options)
                    params = configured.composable_node_descriptions[0].parameters[0]
                    self.assertFalse(params['enable_ground_constraint_in_odometry'])
                    self.assertFalse(params['enable_ground_constraint_in_slam'])
                    if mode == 'gyro_z':
                        self.assertFalse(params['fixed_map_poses'])
                        self.assertEqual(params['slam_correction'], 'C')
                    else:
                        self.assertNotIn('fixed_map_poses', params)
                for args in (dict(tracking='visual'), dict(map_correction_source='vgl')):
                    with self.assertRaisesRegex(ValueError, 'fixed_map_poses'):
                        launch['setup'](dict(gyro_context, fixed_map_poses='true', **args))
                    with self.assertRaisesRegex(ValueError, 'slam_correction'):
                        launch['setup'](dict(gyro_context, slam_correction='C', **args))
                self.assertEqual(gyro.parameters[0]['slam_max_map_size'], 1073)
                _, calibrated = launch['setup'](dict(gyro_context, gyro_bias_rad_s='-0.003'))
                params = calibrated.composable_node_descriptions[0].parameters[0]
                self.assertFalse(params['estimate_start_bias'])
                self.assertEqual(params['gyro_bias_rad_s'], -0.003)
                for kwargs in (dict(gyro_bias_rad_s='nan'), dict(gyro_bias_rad_s='0', tracking='visual'),
                               dict(use_sim_time='true', gazebo_imu_frequency='200')):
                    with self.assertRaises(ValueError):
                        launch['setup'](dict(gyro_context, **kwargs))
            defaults['tracking'] = 'visual'  # Gazebo always passes the stock component explicitly.
            for clock, hz in [('false', ''), ('true', ''), ('true', '200'), ('true', '400')]:
                with self.subTest(clock=clock, hz=hz):
                    context = dict(defaults, map_id='odaiba', use_sim_time=clock, gazebo_imu_frequency=hz)
                    _, container = launch['setup'](context)
                    slam, vgl = container.composable_node_descriptions
                    params, = slam.parameters
                    self.assertEqual(params['load_map_folder_path'], str(assets['map_dir']))
                    self.assertEqual(params['tracking_mode'], int(bool(hz)))
                    self.assertNotIn('visual_slam/imu', dict(vgl.remappings))
                    if hz:
                        self.assertEqual(params['calibration_frequency'], float(hz))
                        self.assertEqual(params['imu_frame'], 'camera_gyro_optical_frame')
                        self.assertEqual(params['imu_qos'], 'SENSOR_DATA')
                        self.assertEqual(dict(slam.remappings)['visual_slam/imu'], '/camera/camera/imu')
                    else:
                        self.assertNotIn('visual_slam/imu', dict(slam.remappings))
            _, parallel = launch['setup'](dict(defaults, map_id='odaiba', rpm_pulses_per_meter='125.5'))
            slam, vgl, ekf = parallel.composable_node_descriptions
            self.assertEqual(slam.parameters[0]['tracking_mode'], 0)
            self.assertEqual(ekf.plugin, 'atd_localization::RpmImuOdometry')
            self.assertEqual(ekf.parameters[0]['pulses_per_meter'], 125.5)
            with self.assertRaises(ValueError):
                launch['setup'](dict(defaults, map_id='odaiba', rpm_pulses_per_meter='nan'))
            from atd_localization.rpm_calibration import save_calibration
            with TemporaryDirectory() as directory:
                path = str(Path(directory) / 'rpm.json')
                save_calibration(path, '001', 600, 5.)
                context = dict(defaults, map_id='odaiba', rpm_calibration_path=path)
                _, calibrated = launch['setup'](context)
                rpm = calibrated.composable_node_descriptions[-1].parameters[0]
                self.assertEqual(rpm['pulses_per_meter'], 120.)
                self.assertEqual(rpm['pico_serial'].args[0], '001')
                _, overridden = launch['setup'](dict(context, rpm_pulses_per_meter='99'))
                self.assertEqual(overridden.composable_node_descriptions[-1].parameters[0]['pulses_per_meter'], 99.)
                _, simulated = launch['setup'](dict(context, use_sim_time='true', gazebo_model_speed='true'))
                self.assertNotIn('pulses_per_meter', simulated.composable_node_descriptions[-1].parameters[0])
            _, replay = launch['setup'](dict(defaults, map_id='odaiba', use_sim_time='true',
                                            replay_bag='/record/test', replay_rate='0.5'))
            slam, vgl, source = replay.composable_node_descriptions
            self.assertEqual(source.plugin, 'atd_localization::StereoBagInput')
            self.assertTrue(all(c.extra_arguments == [{'use_intra_process_comms': True}] for c in (slam, vgl, source)))
            params, = source.parameters
            self.assertEqual((params['left_image'].args[0], params['right_image'].args[0]), ('/left', '/right'))
            self.assertEqual((params['rate'], params['required_image_readers'], params['publish_calibration']),
                             (.5, 2, True))
            self.assertFalse(params['trace_publications'])
            _, diagnostic = launch['setup'](dict(defaults, map_id='odaiba', use_sim_time='true',
                                                replay_bag='/record/test', trace_publications='true'))
            self.assertTrue(diagnostic.composable_node_descriptions[-1].parameters[0]['trace_publications'])
            monitor, container = launch['setup'](dict(defaults, map_id='odaiba', map_correction_source='vgl',
                                                       vgl_frequency='0'))
            slam, vgl = container.composable_node_descriptions
            self.assertEqual(monitor.parameters[0]['map_correction_source'], 'vgl')
            self.assertFalse(slam.parameters[0]['publish_map_to_odom_tf'])
            self.assertTrue(vgl.parameters[0]['publish_map_to_odom_tf'])
            self.assertFalse(vgl.parameters[0]['enable_continuous_localization'])

    def test_gazebo_profile_runs_only_stereo_vo_with_the_simulation_clock(self):
        path = Path(__file__).resolve().parents[1] / 'launch/gazebo.launch.py'
        with fake_launch():
            *_, clock, container = runpy.run_path(str(path))['generate_launch_description']().entities
        self.assertEqual((clock.args[0], clock.default_value, clock.choices), ('use_sim_time', 'true', ['true']))
        tracker, source = container.composable_node_descriptions
        self.assertEqual(source.plugin, 'atd_sensors::GazeboSensorIngress')
        self.assertEqual(source.extra_arguments, tracker.extra_arguments)
        self.assertEqual(container.package, 'rclcpp_components')
        self.assertEqual(tracker.package, 'isaac_ros_cuvslam')
        params, = tracker.parameters
        sim_clock = params['use_sim_time']
        self.assertIs(container.parameters[0]['use_sim_time'], sim_clock)
        self.assertEqual((sim_clock.args[0].name, sim_clock.value_type), ('use_sim_time', bool))
        self.assertEqual((params['num_cameras'], params['min_num_images'], params['tracking_mode']), (2, 2, 0))
        self.assertEqual(params['image_qos'], 'SENSOR_DATA')
        self.assertFalse(params['override_publishing_stamp'])
        self.assertIs(params['enable_ground_constraint_in_odometry'], True)
        self.assertIs(params['enable_ground_constraint_in_slam'], True)
        self.assertFalse(params['enable_localization_n_mapping'])
        self.assertNotIn('slam_max_map_size', params)
        self.assertEqual(params['base_frame'], 'base_link')
        self.assertEqual(params['camera_optical_frames'],
                         ['camera_infra1_optical_frame', 'camera_infra2_optical_frame'])
        remaps = dict(tracker.remappings)
        for index in (0, 1):
            prefix = f'/camera/camera/infra{index + 1}'
            self.assertEqual(remaps[f'visual_slam/image_{index}'], prefix + '/image_rect_raw')
            self.assertEqual(remaps[f'visual_slam/camera_info_{index}'], prefix + '/camera_info')

    def test_bag_vslam_loads_the_mapper_component_for_live_visualization(self):
        path = Path(__file__).resolve().parents[1] / 'launch/bag_vslam.launch.py'
        with fake_launch():
            *_, limit, mode, frame, frequency, bag, rate, player, setup = runpy.run_path(str(path))['generate_launch_description']().entities
            context = {x.args[0]: x.default_value for x in (limit, mode, frame, frequency, bag, rate, player)}
            live, = setup.function(context)
            self.assertEqual(len(live.composable_node_descriptions), 1)
            vo, = setup.function(dict(context, bag_path='drive'))
            container, = setup.function(dict(context, bag_path='drive', tracking_mode='1'))
            rgbd, = setup.function(dict(context, bag_path='drive', tracking_mode='2'))
        for expected_mode, replay in enumerate((vo, container, rgbd)):
            replay_params, = replay.composable_node_descriptions[0].parameters
            self.assertEqual(replay_params['tracking_mode'], expected_mode)
            self.assertIs(replay_params['enable_ground_constraint_in_odometry'], True)
            self.assertIs(replay_params['enable_ground_constraint_in_slam'], True)
        tracker, source = container.composable_node_descriptions
        self.assertEqual(source.plugin, 'atd_localization::StereoBagInput')
        self.assertEqual(source.extra_arguments, [{'use_intra_process_comms': True}])
        sensor_params, = source.parameters
        self.assertEqual(sensor_params['imu_topic'].args[0], '/camera/camera/imu')
        self.assertEqual(sensor_params['required_image_readers'], 1)
        self.assertEqual((container.package, container.executable), ('rclcpp_components', 'component_container_mt'))
        self.assertEqual((tracker.package, tracker.plugin),
                         ('isaac_ros_cuvslam', 'nvidia::isaac_ros::visual_slam::VisualSlamNode'))
        self.assertEqual(tracker.extra_arguments, [{'use_intra_process_comms': True}])
        params, = tracker.parameters
        self.assertTrue(container.parameters[0]['use_sim_time'])
        for flag in ('use_sim_time', 'enable_localization_n_mapping', 'enable_slam_visualization',
                     'enable_landmarks_view', 'publish_map_to_odom_tf', 'publish_odom_to_base_tf'):
            self.assertIs(params[flag], True)
        self.assertEqual(params['path_max_size'], 50000)
        self.assertEqual(mode.choices, ['0', '1', '2'])
        self.assertEqual(params['tracking_mode'], 1)
        self.assertNotIn('visual_slam/depth_0', dict(tracker.remappings))
        for arg, key, type_ in ((frame, 'imu_frame', str), (frequency, 'calibration_frequency', float)):
            self.assertEqual((params[key].args[0].name, params[key].value_type), (arg.args[0], type_))
        self.assertEqual(dict(tracker.remappings)['visual_slam/imu'], '/camera/camera/imu')
        tracker, source = rgbd.composable_node_descriptions
        params, = tracker.parameters
        self.assertEqual((params['tracking_mode'], params['num_cameras'], params['min_num_images']), (2, 2, 2))
        self.assertTrue(params['depth_enable_stereo_tracking'])
        self.assertEqual(params['depth_scale_factor'], 1000.)
        depth = '/camera/camera/depth/image_rect_raw'
        self.assertEqual(dict(tracker.remappings)['visual_slam/depth_0'], depth)
        self.assertEqual(source.parameters[0]['depth_topic'].args[0], depth)
        self.assertEqual(source.parameters[0]['imu_topic'].args[0], '')
        self.assertEqual((limit.args[0], limit.default_value), ('slam_max_map_size', '0'))
        self.assertEqual((params['slam_max_map_size'].args[0].name, params['slam_max_map_size'].value_type),
                         (limit.args[0], int))
        self.assertEqual(params['base_frame'], 'base_link')
        remaps = dict(tracker.remappings)
        for i in (0, 1):
            prefix = f'/camera/camera/infra{i + 1}'
            self.assertEqual(remaps[f'visual_slam/image_{i}'], prefix + '/image_rect_raw')
            self.assertEqual(remaps[f'visual_slam/camera_info_{i}'], prefix + '/camera_info')

    def test_gazebo_mapping_launch_uses_slam_and_shuts_down_with_the_supervisor(self):
        path = Path(__file__).resolve().parents[1] / 'launch/gazebo_mapping.launch.py'
        with fake_launch():
            run_dir, map_dir, container, monitor = runpy.run_path(str(path))['generate_launch_description']().entities
        self.assertEqual([arg.args[0] for arg in (run_dir, map_dir)], ['run_dir', 'map_dir'])
        tracker, source = container.composable_node_descriptions
        self.assertEqual(source.plugin, 'atd_sensors::GazeboSensorIngress')
        params, = tracker.parameters
        self.assertIs(params['enable_ground_constraint_in_odometry'], True)
        self.assertIs(params['enable_ground_constraint_in_slam'], True)
        self.assertTrue(params['enable_localization_n_mapping'])
        self.assertTrue(params['publish_map_to_odom_tf'])
        self.assertTrue(params['use_sim_time'])
        self.assertFalse(params['override_publishing_stamp'])
        self.assertEqual(monitor.executable, 'gazebo_lap_map')
        self.assertEqual([x.name for x in monitor.arguments[1:4:2]], ['run_dir', 'map_dir'])
        self.assertEqual(params['slam_max_map_size'], 0)
        self.assertEqual(monitor.arguments[4:], ['--slam-max-map-size', str(params['slam_max_map_size'])])
        self.assertEqual(monitor.parameters, [{'use_sim_time': True}])
        self.assertIsInstance(monitor.on_exit[0], Shutdown)
        self.assertIsInstance(container.on_exit[0], Shutdown)

    def test_d455_composes_camera_and_vehicle_without_starting_the_recorder(self):
        entities = self.generate(False)
        container, = [action for action in entities if getattr(action, 'executable', None) == 'component_container']
        self.assertEqual(container.arguments, ['--executor-type', 'multi-threaded'])
        groups = [action for action in entities if hasattr(action, 'actions')]
        self.assertEqual(len(groups), 2)
        self.assertTrue(all(group.scoped for group in groups))
        files = [group.actions[0].args[0].args[0] for group in groups]
        self.assertEqual(files, ['/share/atd_sensors/launch/d455.launch.py',
                                 '/share/atd_vehicle_description/launch/vehicle.launch.py'])
        for group in groups:
            self.assertEqual(dict(group.actions[0].launch_arguments)['target_container'], '/' + container.name)
        self.assertFalse(any(getattr(action, 'package', None) == 'atd_recording' for action in entities))

    def test_manual_adds_one_input_include_and_does_not_start_a_second_bridge(self):
        groups = self.groups(True)
        self.assertEqual(len(groups), 3)
        self.assertTrue(all(group.scoped for group in groups))
        files = [group.actions[0].args[0].args[0] for group in groups]
        self.assertEqual(files.count('/share/atd_web_bridge/launch/input.launch.py'), 1)
        self.assertFalse(any(path.endswith('/bridge.launch.py') for path in files))
        inputs = groups[files.index('/share/atd_web_bridge/launch/input.launch.py')].actions[0]
        self.assertEqual(dict(inputs.launch_arguments)['pico_telemetry_qos_depth'].perform(
            {'pico_telemetry_qos_depth': '10'}), '10')

    def test_manual_starts_calibrated_rpm_in_the_d455_container_without_a_map(self):
        from atd_bringup.launching import description
        from atd_localization.rpm_calibration import save_calibration

        with TemporaryDirectory() as directory, fake_launch():
            entities = description(manual=True).entities
            defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            self.assertNotIn('map_id', defaults)
            setup, = [e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'start_manual_camera']
            path = str(Path(directory) / 'rpm.json')
            context = dict(defaults, rpm_calibration_path=path)
            fallback, sensor_target, camera = setup(context)
            self.assertEqual(dict(camera.actions[0].launch_arguments)['target_container'], '/' + fallback.name)
            self.assertEqual(sensor_target.args, ('sensor_target_container', '/' + fallback.name))

            save_calibration(path, '001', 42, 1.)
            container, sensor_target, camera = setup(context)
            self.assertEqual(dict(camera.actions[0].launch_arguments)['target_container'],
                             '/' + container.name)
            self.assertEqual(sensor_target.args, ('sensor_target_container', '/' + container.name))
            rpm, = container.composable_node_descriptions
            self.assertEqual(rpm.plugin, 'atd_localization::RpmImuOdometry')
            params, = rpm.parameters
            self.assertEqual(params['pulses_per_meter'], 42.)
            self.assertEqual((params['pico_serial'].args[0], params['pico_serial'].value_type), ('001', str))
            self.assertEqual(rpm.extra_arguments, [{'use_intra_process_comms': True}])

            fallback, _, camera = setup(dict(context, propo='false'))
            self.assertEqual(dict(camera.actions[0].launch_arguments)['target_container'], '/' + fallback.name)
            message, fallback, _, camera = setup(dict(context, pico_serial='002'))
            self.assertIn('シリアルが一致しません', message.msg)
            self.assertEqual(dict(camera.actions[0].launch_arguments)['target_container'], '/' + fallback.name)

            Path(path).write_text('invalid JSON', encoding='utf-8')
            message, fallback, _, camera = setup(context)
            self.assertIn('校正を確認してください', message.msg)
            self.assertEqual(dict(camera.actions[0].launch_arguments)['target_container'], '/' + fallback.name)

    def test_config_and_profile_values_are_deliberately_mapped_to_each_child(self):
        camera, vehicle, inputs = [dict(group.actions[0].launch_arguments) for group in self.groups(True)]
        self.assertEqual(camera['config'].name, 'camera_config')
        self.assertEqual(camera['serial'].name, 'camera_serial')
        self.assertEqual(camera['emitter_enabled'].name, 'camera_emitter')
        self.assertEqual(camera['target_container'], '/atd_recording_camera_container')
        self.assertNotIn('profile', camera)
        self.assertEqual(vehicle['config'].name, 'vehicle_config')
        self.assertEqual(vehicle['profile'].name, 'vehicle_profile')
        self.assertEqual(inputs['config'].name, 'config')
        self.assertEqual(inputs['profile'].name, 'profile')
        self.assertEqual(inputs['vehicle_profile'].name, 'vehicle_profile')
        self.assertIs(vehicle['profile'], inputs['vehicle_profile'])
        self.assertNotIn('camera_config', inputs)
        self.assertEqual(inputs['recording'].name, 'recording')
        self.assertEqual(inputs['recording_profile'].name, 'recording_profile')
        self.assertEqual(inputs['recording_config'].name, 'recording_config')
        self.assertEqual(inputs['recording_max_cache_bytes'].name, 'recording_max_cache_bytes')
        self.assertEqual(inputs['recording_stereo_ir_queue_depth'].name, 'recording_stereo_ir_queue_depth')
        self.assertEqual(inputs['recording_stereo_ir_reliability'].name, 'recording_stereo_ir_reliability')
        self.assertEqual(inputs['recording_default_stereo_ir_reliability'], 'reliable')
        self.assertNotIn('recording_config', camera)
        self.assertNotIn('recording_config', vehicle)

    def test_recording_placement_composes_camera_in_both_comparison_modes(self):
        from atd_bringup.launching import description

        with fake_launch():
            entities = description(manual=True).entities
            defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            self.assertEqual(defaults['recording_placement'], 'separate')
            setup, = [e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'start_manual_camera']
            context = dict(defaults, propo='false')
            for profile in ('stereo_calib', 'stereo_rgb_calib'):
                _, _, preview = setup(dict(context, recording_placement='default', recording_profile=profile))
                self.assertEqual(dict(preview.actions[0].launch_arguments)['calibration_mode'], profile)
            legacy_camera, = setup(dict(context, recording_placement='default', rpm_calibration_path=''))
            self.assertNotIn('target_container', dict(legacy_camera.actions[0].launch_arguments))
            separate, separate_target, camera = setup(dict(context, recording_placement='separate'))
            shared, shared_target, recorder_target, other_camera = setup(dict(context, recording_placement='shared'))
            self.assertEqual(separate.arguments, shared.arguments)
            target = '/' + separate.name
            self.assertEqual('/' + shared.name, target)
            self.assertEqual(separate_target.args, ('sensor_target_container', target))
            self.assertEqual(shared_target.args, separate_target.args)
            self.assertEqual(recorder_target.args, ('recording_target_container', target))
            for group in (camera, other_camera):
                self.assertEqual(dict(group.actions[0].launch_arguments)['target_container'], target)
            inputs = next(e for e in entities if hasattr(e, 'actions') and
                          e.actions[0].args[0].args[0].endswith('/input.launch.py'))
            forward = dict(inputs.actions[0].launch_arguments)['recording_target_container']
            self.assertEqual(forward.perform(context), '')
            self.assertEqual(forward.perform(dict(context, recording_target_container=target)), target)
            pico = dict(inputs.actions[0].launch_arguments)['pico_target_container']
            self.assertEqual(pico.perform(context), '/atd_input_container')
            self.assertEqual(pico.perform(dict(context, sensor_target_container=target)), target)
            vehicle = next(e for e in entities if hasattr(e, 'actions') and
                           e.actions[0].args[0].args[0].endswith('/vehicle.launch.py'))
            self.assertEqual(dict(vehicle.actions[0].launch_arguments)['target_container'].perform(
                dict(context, sensor_target_container=target)), target)

    def test_shared_inputs_load_their_existing_components(self):
        source = Path(__file__).resolve().parents[2]
        for package, launch_file, plugin in (
                ('atd_joy', 'joy', 'JoyNode'), ('atd_teleop', 'teleop', 'TeleopNode'),
                ('atd_vehicle_interface', 'pico', 'PicoNode'), ('atd_rc_input', 'rc', 'RcInputNode'),
                ('atd_vehicle_description', 'vehicle', 'VehicleDescriptionNode')):
            with self.subTest(package=package), fake_launch():
                launch = runpy.run_path(str(source / package / 'launch' / f'{launch_file}.launch.py'))
                entities = launch['generate_launch_description']().entities
                defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
                target = '/atd_test_container'
                load, = launch['start'](dict(defaults, target_container=target))
                self.assertEqual(load.target_container, target)
                component, = load.composable_node_descriptions
                self.assertEqual((component.package, component.plugin), (package, f'{package}::{plugin}'))
                self.assertEqual(component.extra_arguments, [{'use_intra_process_comms': True}])

    def test_persistent_camera_defaults_and_stream_contract_are_declared(self):
        from atd_bringup.launching import CAMERA_ARGUMENTS
        declarations = {value.args[0]: value.default_value for value in self.generate(True)
                        if hasattr(value, 'default_value')}
        self.assertEqual(declarations['camera_config'], '/data/results/runs/bringup/d455.yaml')
        self.assertEqual(declarations['diagnostics_period'], '1.0')
        self.assertEqual(declarations['vehicle_profile'], '/data/results/runs/vehicle/layout.yaml')
        self.assertTrue(all(key in declarations for key in CAMERA_ARGUMENTS))
        self.assertEqual(declarations['recording'], 'true')
        self.assertEqual(declarations['recording_profile'], 'mapping')
        self.assertEqual(declarations['recording_config'], '')
        self.assertEqual(declarations['recording_max_cache_bytes'], '')
        self.assertEqual(declarations['recording_stereo_ir_queue_depth'], '')
        self.assertEqual(declarations['recording_stereo_ir_reliability'], '')

    def test_jetson_recording_profiles_start_one_configured_jtop(self):
        launch_dir = Path(__file__).resolve().parents[1] / 'launch'
        for profile in ('input', 'joy_drive', 'manual', 'localization', 'autonomous', 'd455'):
            for jetson in ('0', '1'):
                with self.subTest(profile=profile, jetson=jetson), fake_launch(), \
                        patch.dict(os.environ, ATD_SERIAL_ACCESS=jetson):
                    entry = runpy.run_path(str(launch_dir / f'{profile}.launch.py'))
                    entities = entry['generate_launch_description']().entities
                    nodes = [e for e in entities if getattr(e, 'package', None) == 'isaac_ros_jetson_stats']
                    if jetson == '0' or profile == 'd455':
                        self.assertEqual(nodes, [])
                        continue
                    node, = nodes
                    arguments = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
                    self.assertEqual(arguments['jtop'], 'true')
                    self.assertEqual(arguments['jtop_config'], '/share/atd_bringup/config/jetson_stats.yaml')
                    self.assertEqual((node.executable, node.name), ('jtop', 'jtop'))
                    self.assertFalse(hasattr(node, 'prefix'))
                    self.assertEqual(node.parameters[0].name, 'jtop_config')
                    self.assertEqual(node.condition.args[0].name, 'jtop')
                    self.assertEqual(node.remappings, [('diagnostics', '/system/jetson/diagnostics')])

    def test_drive_profiles_select_joy_writer_and_matching_pico_with_or_without_camera(self):
        launch_dir = Path(__file__).resolve().parents[1] / 'launch'
        for profile, drive_default, recording_default, camera in (
                ('joy_drive', 'true', 'inputs', False), ('manual', 'true', 'mapping', True),
                ('localization', 'false', 'mapping', True)):
            with self.subTest(profile=profile), fake_launch():
                entry = runpy.run_path(str(launch_dir / f'{profile}.launch.py'))
                entities = entry['generate_launch_description']().entities
                arguments = {e.args[0]: e for e in entities if hasattr(e, 'default_value')}
                self.assertEqual(arguments['joy_drive'].default_value, drive_default)
                self.assertEqual(arguments['joy_drive'].choices, ['true', 'false'])
                self.assertEqual(arguments['joy_drive_port'].default_value, '')
                self.assertEqual(arguments['pico_serial'].default_value, '')
                self.assertEqual(arguments['recording_profile'].default_value, recording_default)
                self.assertFalse(any(getattr(e, 'executable', None) == 'joy_drive' for e in entities))
                writer, = [e for e in entities if getattr(e, 'target_container', None) == '/atd_input_container']
                self.assertEqual([v.name for v in writer.condition.args[0].args], ['teleop', 'joy_drive'])
                component, = writer.composable_node_descriptions
                self.assertEqual((component.plugin, component.name), ('atd_vehicle_interface::JoyDriveNode', 'atd_joy_drive'))
                self.assertEqual(component.extra_arguments, [{'use_intra_process_comms': True}])
                params, = component.parameters
                expected = {'port': ('joy_drive_port', str), 'serial': ('pico_serial', str)}
                if profile == 'joy_drive':
                    self.assertEqual(arguments['receiverless'].default_value, 'false')
                    self.assertEqual(arguments['receiverless'].choices, ['true', 'false'])
                    expected['receiverless'] = ('receiverless', bool)
                else:
                    self.assertNotIn('receiverless', arguments)
                self.assertEqual({k: (v.args[0].name, v.value_type) for k, v in params.items()}, expected)
                if profile == 'manual':
                    setup, = [e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'start_manual_camera']
                    entities = [*entities, *setup(dict(rpm_calibration_path='', recording_placement='separate'))]
                included = [e.actions[0].args[0].args[0] for e in entities if hasattr(e, 'actions')]
                self.assertEqual(included.count('/share/atd_web_bridge/launch/input.launch.py'), 1)
                self.assertEqual('/share/atd_sensors/launch/d455.launch.py' in included, camera)
                self.assertEqual('camera_config' in arguments, camera)

    def test_jetson_saved_map_profiles_use_the_separate_gyro_stream(self):
        from atd_bringup.launching import description
        with fake_launch():
            for profile in ('localization', 'autonomous'):
                with self.subTest(profile=profile):
                    entities = description(**{profile: True}).entities
                    defaults = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
                    self.assertEqual(defaults['tracking'], 'gyro_z')
                    self.assertEqual(defaults['slam_correction'], '')
                    setup, = [e.function for e in entities
                              if hasattr(e, 'function') and e.function.__name__ == 'setup_tracking_camera']
                    self.assertEqual([e.args for e in setup(defaults)],
                                     [('enable_gyro', 'true'), ('unite_imu_method', '0')])
                    self.assertEqual(setup(dict(defaults, tracking='visual')), [])
                    for conflict in (dict(enable_gyro='false'), dict(unite_imu_method='2')):
                        with self.assertRaises(ValueError):
                            setup(dict(defaults, **conflict))

    def test_localization_wires_planner_horizon_and_controller_to_the_vehicle_profile(self):
        from atd_bringup.launching import description
        with fake_launch():
            entities = description(localization=True).entities
            context = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            planning = next(e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'planning')
            plan_arguments = lambda ctx: dict(planning(ctx)[0].actions[0].launch_arguments)
            self.assertEqual(float(plan_arguments(context)['horizon_m']), 2.)
            context['max_lookahead_m'] = '3.5'
            self.assertEqual(float(plan_arguments(context)['horizon_m']), 3.5)
            groups = [g for e in entities for g in (e.function(context) if hasattr(e, 'function') else [e])
                      if hasattr(g, 'actions')]
        included = [group.actions[0] for group in groups]
        self.assertEqual([entry.args[0].args[0] for entry in included], [
            '/share/atd_sensors/launch/d455.launch.py', '/share/atd_vehicle_description/launch/vehicle.launch.py',
            '/share/atd_web_bridge/launch/input.launch.py', '/share/atd_localization/launch/localization.launch.py',
            '/share/atd_planning/launch/planning.launch.py', '/share/atd_control/launch/control.launch.py'])
        self.assertEqual(dict(included[0].launch_arguments)['target_container'], '/atd_localization_container')
        self.assertEqual(dict(included[0].launch_arguments)['emitter_enabled'].perform(context), 'false')
        self.assertNotIn('ftg_emitter', context)
        self.assertEqual({k: v.name for k, v in included[-3].launch_arguments},
                         {k: k for k in ('map_id', 'results_root', 'engine_dir', 'map_correction_source', 'vgl_frequency',
                                         'tracking', 'gyro_bias_rad_s', 'ground_constraint', 'fixed_map_poses', 'slam_correction',
                                         'rpm_pulses_per_meter', 'rpm_calibration_path', 'rpm_gyro_topic')})
        self.assertEqual({k: v.name for k, v in included[-2].launch_arguments if k != 'horizon_m'},
                         {k: k for k in ('map_id', 'results_root', 'line')})
        self.assertEqual({k: v.name for k, v in included[-1].launch_arguments}, {
            'profile': 'vehicle_profile', 'min_lookahead_m': 'min_lookahead_m',
            'lookahead_time_s': 'lookahead_time_s', 'max_lookahead_m': 'max_lookahead_m',
            'feedforward_path': 'feedforward_path', 'speed_kp': 'speed_kp', 'speed_ki': 'speed_ki', 'speed_kd': 'speed_kd'})

    def test_sensor_only_profile_does_not_start_or_configure_a_recorder(self):
        entities = self.generate(False)
        declarations = {value.args[0] for value in entities if hasattr(value, 'default_value')}
        self.assertTrue({'recording', 'recording_profile', 'recording_config',
                         'recording_max_cache_bytes', 'recording_stereo_ir_queue_depth',
                         'recording_stereo_ir_reliability',
                         'joy_drive'}.isdisjoint(declarations))
        self.assertFalse(any(getattr(e, 'executable', None) == 'joy_drive' for e in entities))

    def test_ftg_uses_live_depth_and_stereo_without_a_pico_writer(self):
        launch = Path(__file__).resolve().parents[1] / 'launch/ftg.launch.py'
        with fake_launch():
            entities = runpy.run_path(str(launch))['generate_launch_description']().entities
            arguments = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            groups = [e.actions[0] for e in entities if hasattr(e, 'actions')]
            included = {e.args[0].args[0]: dict(e.launch_arguments) for e in groups}
            camera = included['/share/atd_sensors/launch/d455.launch.py']
            for stream in ('enable_infra1', 'enable_infra2', 'enable_depth', 'enable_gyro'):
                self.assertEqual(camera[stream], 'true')
            self.assertEqual(camera['target_container'], '/atd_ftg_container')
            self.assertEqual(camera['emitter_enabled'].perform(arguments), 'false')
            for requested in ('true', 'alternating'):
                self.assertEqual(camera['emitter_enabled'].perform(dict(arguments, ftg_emitter=requested)), requested)
            self.assertEqual(included['/share/atd_web_bridge/launch/input.launch.py']['ftg_tuning'], 'true')
            self.assertNotIn('map_id', arguments)
            self.assertFalse(any(getattr(e, 'package', None) == 'atd_vehicle_interface' for e in entities))
            setup = next(e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'setup_ftg')
            calibration = {'pico_serial': '001', 'rpm_pulses_per_meter': 100.0}
            with patch('atd_localization.rpm_calibration.load_calibration', return_value=calibration):
                fixed = setup(arguments)
                self.assertIn(('infra_profile', '640x480x30'), [e.args for e in fixed])
                self.assertIn(('depth_profile', '640x480x30'), [e.args for e in fixed])
                alternating = setup(dict(arguments, ftg_emitter='alternating'))
                self.assertFalse(any(e.args and e.args[0] in ('infra_profile', 'depth_profile') for e in alternating))
                container = fixed[-1]
                rpm, ftg = container.composable_node_descriptions
                self.assertEqual(container.name, 'atd_ftg_container')
                self.assertEqual(rpm.plugin, 'atd_localization::RpmImuOdometry')
                self.assertEqual(ftg.plugin, 'atd_ftg::DepthFTGNode')
                self.assertEqual(arguments['ftg_depth_preview'], 'false')
                debug = setup(dict(arguments, ftg_depth_preview='true'))[-1]
                _, planner = debug.composable_node_descriptions
                self.assertEqual(planner.parameters[-1], {'depth_preview': True})
                self.assertEqual(arguments['ftg_depth_filter'], 'false')
                self.assertEqual(arguments['ftg_floor_imu'], 'false')
                compare = setup(dict(arguments, ftg_floor_imu='true', ftg_emitter='true'))
                self.assertTrue(any('エミッター起動要求 ON' in getattr(item, 'msg', '') for item in compare))
                self.assertIn(('enable_accel', 'true'), [item.args for item in compare[:-1]])
                self.assertIn(('unite_imu_method', '0'), [item.args for item in compare[:-1]])
                _, observer = compare[-1].composable_node_descriptions
                self.assertEqual(observer.parameters[-2:], [{'floor_imu': True}, {'depth_preview': True}])
                self.assertEqual(dict(observer.remappings)['~/accel'], '/camera/camera/accel/sample')
                self.assertEqual(dict(observer.remappings)['~/gyro'], '/camera/camera/gyro/sample')
                for override in ({'enable_accel': 'false'}, {'unite_imu_method': '2'}):
                    with self.assertRaisesRegex(ValueError, 'enable_accel'):
                        setup(dict(arguments, ftg_floor_imu='true', **override))
                self.assertEqual(arguments['ftg_eye_level'], 'false')
                eye = setup(dict(arguments, ftg_eye_level='true', ftg_depth_preview='true'))[-1]
                _, eye_planner = eye.composable_node_descriptions
                self.assertEqual(eye_planner.parameters[-2:], [
                    {'depth_filter': True, 'vertical_scan': True, 'eye_level': True}, {'depth_preview': True}])
                with self.assertRaisesRegex(ValueError, '両方'):
                    setup(dict(arguments, ftg_eye_level='true', ftg_target_speed_mps='.3'))
                self.assertEqual(arguments['ftg_vertical_scan'], 'false')
                scan = setup(dict(arguments, ftg_vertical_scan='true'))[-1]
                self.assertEqual(scan.composable_node_descriptions[-1].parameters[-1],
                                 {'depth_filter': True, 'vertical_scan': True})
                filtered = setup(dict(arguments, ftg_depth_filter='true', ftg_depth_preview='true'))[-1]
                self.assertEqual(filtered.composable_node_descriptions[-1].parameters[-2:],
                                 [{'depth_filter': True}, {'depth_preview': True}])
                self.assertEqual(ftg.extra_arguments, [{'use_intra_process_comms': True}])
                self.assertEqual(dict(ftg.remappings), {
                    '~/depth': '/camera/camera/depth/image_rect_raw',
                    '~/camera_info': '/camera/camera/depth/camera_info',
                    '~/odometry': '/localization/rpm_imu/odom',
                })
                with self.assertRaisesRegex(ValueError, 'pico_serial'):
                    setup({**arguments, 'pico_serial': '002'})

    def test_ftg_drive_requires_both_limits_and_uses_measured_wheelbase_without_ff(self):
        launch = Path(__file__).resolve().parents[1] / 'launch/ftg.launch.py'
        with fake_launch(), TemporaryDirectory() as directory:
            entities = runpy.run_path(str(launch))['generate_launch_description']().entities
            arguments = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            setup = next(e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'setup_ftg')
            with self.assertRaisesRegex(ValueError, '両方'):
                setup({**arguments, 'ftg_target_speed_mps': '0.3'})
            config = Path(directory) / 'ftg.yaml'
            limits = {'ftg_target_speed_mps': '0.3', 'ftg_throttle_max': '0.08',
                      'vehicle_profile': str(Path(directory) / 'absent-layout.yaml'),
                      'auto_calibration_path': str(Path(directory) / 'absent-output.yaml')}
            with patch('atd_bringup.ftg.DEFAULT_FTG_CONFIG', str(config)):
                with self.assertRaisesRegex(ValueError, r'見つかりません: .*ftg\.yaml.*ftg\.example\.yaml'):
                    setup({**arguments, **limits})
            example = launch.parents[1] / 'config/ftg.example.yaml'
            with self.assertRaisesRegex(ValueError, r'未設定.*wheelbase.*steering_limit。'):
                setup({**arguments, **limits, 'ftg_config': str(example)})
            config.write_text('''/depth_ftg:
  ros__parameters:
    wheelbase: 0.27
    vehicle_length: 0.43
    vehicle_width: 0.19
    rear_axle_to_rear: 0.06
    rear_axle_height: 0.04
    body_height: 0.12
    steering_limit: 0.4
    speed_tau: 0.3
    deceleration: 1.1
    eye_level: true
''')
            output = Path(directory) / 'auto_drive.yaml'
            output.touch()
            driving = {**arguments, **limits, 'ftg_config': str(config), 'auto_calibration_path': str(output)}
            eye_drive = dict(driving, ftg_eye_level='true', ftg_depth_preview='true')
            with patch('atd_localization.rpm_calibration.load_calibration', return_value=None):
                for choice in (driving, eye_drive):
                    with self.assertRaisesRegex(ValueError, 'RPM 校正'):
                        setup(choice)
            with patch('atd_localization.rpm_calibration.load_calibration',
                       return_value={'pico_serial': '001', 'rpm_pulses_per_meter': 100.0}):
                _, planner, controller = setup(driving)[-1].composable_node_descriptions
                self.assertEqual(controller.plugin, 'atd_vehicle_interface::FtgDriveNode')
                self.assertEqual(controller.parameters[0], {
                    'port': '', 'serial': '001', 'auto_calibration_path': str(output),
                    'wheelbase': 0.27, 'target_speed_mps': 0.3, 'throttle_max': 0.08,
                })
                self.assertEqual(planner.parameters[-1]['speed_limit'], 0.3)
                self.assertEqual(planner.parameters[-1]['wheelbase'], 0.27)
                self.assertFalse(planner.parameters[-1]['eye_level'])
                with self.assertRaisesRegex(ValueError, '標準の RPM'):
                    setup({**driving, 'ftg_odometry_topic': '/some_odom'})

                rpm, eye, drive = setup(eye_drive)[-1].composable_node_descriptions
                self.assertEqual(rpm.plugin, 'atd_localization::RpmImuOdometry')
                self.assertEqual(eye.plugin, planner.plugin)
                self.assertEqual(eye.remappings, planner.remappings)
                params = {k: v for group in eye.parameters for k, v in group.items()}
                for key in ('eye_level', 'vertical_scan', 'depth_filter', 'depth_preview'):
                    self.assertIs(params[key], True)
                self.assertEqual(params['speed_limit'], 0.3)
                self.assertEqual(drive.plugin, controller.plugin)
                self.assertEqual(drive.parameters, controller.parameters)
                with patch('atd_web_bridge.ftg_tuning.load', return_value=[30, 55, 150, 41, 20]):
                    _, saved, writer = setup(eye_drive)[-1].composable_node_descriptions
                    self.assertIn({'ftg_tuning': [30, 55, 150, 41, 20]}, saved.parameters)
                    self.assertEqual(writer.parameters, controller.parameters)
                for override, message in [
                        ({'propo': 'false'}, '標準の RPM'),
                        ({'ftg_odometry_topic': '/custom'}, '標準の RPM'),
                        ({'ftg_target_speed_mps': '1.1'}, '目標車速'),
                        ({'ftg_throttle_max': '0'}, 'スロットル上限'),
                        ({'auto_calibration_path': limits['auto_calibration_path']}, 'auto_calibration_path')]:
                    with self.assertRaisesRegex(ValueError, message):
                        setup({**eye_drive, **override})

    def test_ftg_standard_vehicle_defaults_with_legacy_empty_fields(self):
        from atd_bringup.ftg import measured_parameters
        from atd_vehicle_layout.profile import default_profile, save

        root = Path(__file__).resolve().parents[1]
        with fake_launch(), TemporaryDirectory() as directory:
            config = Path(directory) / 'ftg.yaml'
            original = (root / 'config/ftg.example.yaml').read_text()
            config.write_text(original)
            layout = Path(directory) / 'layout.yaml'
            profile = default_profile()
            for key, distance in dict(wheelbase=.257, body_length=.37, body_width=.185,
                                      body_height=.14, rear_overhang=.0535).items():
                profile['dimensions'][key] = {'value_m': distance, 'source': 'manual'}
            save(layout, profile)
            output = Path(directory) / 'auto_drive.yaml'
            output.write_text('schema: atd.auto_drive.v1\nsteering: [{angle_deg: -21.9}, '
                              '{angle_deg: 0}, {angle_deg: 23}]\n')
            entities = runpy.run_path(str(root / 'launch/ftg.launch.py'))['generate_launch_description']().entities
            setup = next(e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'setup_ftg')
            args = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
            args.update(vehicle_profile=str(layout), auto_calibration_path=str(output))
            drive = dict(args, ftg_target_speed_mps='0.3', ftg_throttle_max='0.08')
            with patch('atd_bringup.ftg.DEFAULT_FTG_CONFIG', str(config)), \
                    patch('atd_localization.rpm_calibration.load_calibration') as rpm:
                rpm.return_value = None
                preview = setup(dict(args, vehicle_profile='', auto_calibration_path=''))[-1]
                planner, = preview.composable_node_descriptions
                self.assertEqual(planner.parameters[0], {
                    'rear_axle_height': .036, 'speed_tau': .057, 'deceleration': 6.3,
                    'base_frame': 'base_link',
                })
                with self.assertRaisesRegex(ValueError, 'RPM 校正'):
                    setup(drive)
                rpm.return_value = {'pico_serial': '001', 'rpm_pulses_per_meter': 100.0}
                for context, count in ((args, 2), (drive, 3)):
                    actions = setup(context)
                    nodes = actions[-1].composable_node_descriptions
                    self.assertEqual(len(nodes), count)
                    params = nodes[1].parameters[0]
                    self.assertEqual(params['rear_axle_height'], .036)
                    self.assertEqual(params['speed_tau'], .057)
                    self.assertEqual(params['deceleration'], 6.3)
                    self.assertEqual(params['wheelbase'], .257)
                    self.assertAlmostEqual(params['steering_limit'], math.radians(21.9))
                    self.assertTrue(any('再校正前' in getattr(a, 'msg', '') for a in actions))
            self.assertEqual(config.read_text(), original)
            config.write_text('depth_ftg:\n  ros__parameters:\n    speed_tau: 0.15\n')
            params = measured_parameters(config, layout, output)
            self.assertEqual((params['speed_tau'], params['deceleration']), (.15, 6.3))
            for invalid in ['0', '-1', '.nan', 'false', '"0.036"']:
                config.write_text(f'depth_ftg:\n  ros__parameters:\n    rear_axle_height: {invalid}\n')
                with self.assertRaisesRegex(ValueError, '項目: rear_axle_height。'):
                    measured_parameters(config, layout, output)

    def test_ftg_uses_measured_layout_and_steering_for_unset_fields(self):
        from atd_bringup.ftg import measured_parameters
        from atd_vehicle_layout.profile import default_profile, save

        with TemporaryDirectory() as directory:
            ftg = Path(directory) / 'ftg.yaml'
            layout = Path(directory) / 'layout.yaml'
            output = Path(directory) / 'auto_drive.yaml'
            ftg.write_text('''/depth_ftg:
  ros__parameters:
    vehicle_width: 0.2
    body_height: null
    rear_axle_height: 0.04
    speed_tau: 0.35
    deceleration: 1.1
    planning_hz: 20.0
''')
            profile = default_profile()
            for key, distance in dict(wheelbase=.26, body_length=.43, body_width=.19,
                                      body_height=.13, rear_overhang=.06).items():
                profile['dimensions'][key] = {'value_m': distance, 'source': 'manual'}
            profile['dimensions']['body_height']['source'] = 'cad_candidate'
            save(layout, profile)
            output.write_text('''schema: atd.auto_drive.v1
steering:
  - {angle_deg: -22, servo_us: 1350}
  - {angle_deg: 0, servo_us: 1500}
  - {angle_deg: 18, servo_us: 1620}
''')
            with self.assertRaisesRegex(ValueError, '項目: body_height。'):
                measured_parameters(ftg, layout, output)
            profile['dimensions']['body_height']['source'] = 'manual'
            save(layout, profile)
            self.assertEqual(measured_parameters(ftg, layout, output), {
                'wheelbase': .26, 'vehicle_length': .43, 'vehicle_width': .2, 'rear_axle_to_rear': .06,
                'rear_axle_height': .04, 'body_height': .13, 'steering_limit': math.radians(18),
                'speed_tau': .35, 'deceleration': 1.1, 'planning_hz': 20.,
            })

    def test_autonomous_uses_one_pico_writer_and_one_speed_limit(self):
        launch = Path(__file__).resolve().parents[1] / 'launch/autonomous.launch.py'
        with fake_launch():
            entities = runpy.run_path(str(launch))['generate_launch_description']().entities
        arguments = {e.args[0]: e.default_value for e in entities if hasattr(e, 'default_value')}
        self.assertNotIn('joy_drive', arguments)
        self.assertEqual(arguments['joy_modes'], 'false')
        self.assertEqual(arguments['max_speed_mps'], '5.0')
        self.assertEqual(arguments['auto_calibration_path'], '/data/results/runs/vehicle/auto_drive.yaml')
        writer, = [e for e in entities if getattr(e, 'package', None) == 'atd_vehicle_interface']
        self.assertEqual(writer.executable, 'auto_drive')
        shutdown, = writer.on_exit
        self.assertIsInstance(shutdown, Shutdown)
        self.assertIn('Pico 出力ノードが終了', shutdown.reason)
        params, = writer.parameters
        self.assertEqual(params['port'].args[0].name, 'auto_drive_port')
        self.assertEqual(params['serial'].args[0].name, 'pico_serial')
        self.assertEqual(params['map_id'].args[0].name, 'map_id')
        self.assertEqual(params['line'].args[0].name, 'line')
        self.assertEqual(params['joy_modes'].args[0].name, 'joy_modes')
        self.assertIs(params['joy_modes'].value_type, bool)
        self.assertTrue(params['drive_tuning'])
        self.assertEqual(params['results_root'].args[0].name, 'results_root')
        groups = [e.actions[0] for e in entities if hasattr(e, 'actions')]
        included = {e.args[0].args[0]: dict(e.launch_arguments) for e in groups}
        self.assertIn('/share/atd_sensors/launch/d455.launch.py', included)
        self.assertIn('/share/atd_localization/launch/localization.launch.py', included)
        self.assertEqual(included['/share/atd_sensors/launch/d455.launch.py']['target_container'], '/atd_localization_container')
        self.assertEqual(included['/share/atd_sensors/launch/d455.launch.py']['emitter_enabled'].perform(arguments), 'false')
        self.assertNotIn('ftg_emitter', arguments)
        controller = included['/share/atd_control/launch/control.launch.py']
        self.assertEqual(included['/share/atd_web_bridge/launch/input.launch.py']['drive_tuning'], 'true')
        self.assertEqual(controller['drive_tuning'], 'true')
        for key in ('min_lookahead_m', 'lookahead_time_s', 'max_lookahead_m', 'speed_kp', 'speed_ki', 'speed_kd'):
            self.assertIs(controller[key], params[key].args[0])
        self.assertIs(controller['max_target_speed_mps'], params['max_speed_mps'].args[0])
        self.assertIs(controller['feedforward_path'], params['feedforward_path'].args[0])
        bridge = included['/share/atd_web_bridge/launch/input.launch.py']
        self.assertIs(bridge['feedforward_path'], controller['feedforward_path'])
        self.assertIs(bridge['auto_calibration_path'], params['auto_calibration_path'].args[0])
        # Explicit map_id/line on the CLI bypasses the chooser. Validate the saved line before the writer starts.
        context = {**arguments, 'map_id': 'course_a', 'line': 'custom'}
        planning = next(e.function for e in entities if hasattr(e, 'function') and e.function.__name__ == 'planning')
        coords = [[0., 0.], [1., 0.]]
        route = dict(points=coords, profile=[[i, x, y, 0, 0, .2, 0] for i, (x, y) in enumerate(coords)])
        doc = json.dumps(dict(frame='map', closed=False, lines={'custom': route})).encode()
        with fake_launch(), patch('atd_localization.assets.map_metadata', return_value={}) as meta, \
                patch('atd_localization.assets.verified_hdmap', return_value=doc):
            group, = planning(context)
            self.assertEqual(dict(group.actions[0].launch_arguments)['line'].perform(context), 'custom')
            self.assertEqual(dict(group.actions[0].launch_arguments)['reference_line_topic'], '/vehicle/drive_tuning')
            meta.assert_called_once_with('/data/results', 'course_a')
            with self.assertRaisesRegex(ValueError, 'raceline'):
                planning({**context, 'line': 'raceline'})


if __name__ == '__main__':
    unittest.main()
