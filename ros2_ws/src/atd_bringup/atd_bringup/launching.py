"""D455/vehicle/input の launch 引数を scope ごとに分離する。"""
from pathlib import Path

from atd_bringup.jetson_stats import jetson_stats_actions
from atd_bringup.monitor_launch import monitoring_actions

CAMERA_ARGUMENTS = ('enable_infra1', 'enable_infra2', 'enable_color', 'enable_depth',
                    'enable_accel', 'enable_gyro', 'infra_profile', 'color_profile',
                    'depth_profile', 'accel_fps', 'gyro_fps', 'unite_imu_method')
INPUT_ARGUMENTS = ('config', 'profile', 'joy_config', 'teleop', 'teleop_profile', 'teleop_config',
                   'propo', 'pico_config', 'pico_serial', 'pico_sensor_path', 'pico_telemetry_qos_depth', 'rc_config', 'rc_profile',
                   'vehicle_profile', 'recording', 'recording_profile', 'recording_config',
                   'recording_max_cache_bytes', 'recording_stereo_ir_queue_depth',
                   'recording_stereo_ir_reliability')


def description(manual=False, localization=False, camera=True, autonomous=False, ftg=False):
    localization = localization or autonomous
    manual = manual or localization or ftg
    manual_camera = manual and camera and not (localization or ftg)
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import (
        DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
        SetLaunchConfiguration, Shutdown,
    )
    from launch.conditions import IfCondition
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import AndSubstitution, LaunchConfiguration
    from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
    from launch_ros.descriptions import ComposableNode
    from launch_ros.parameter_descriptions import ParameterValue

    def share(package):
        return Path(get_package_share_directory(package))

    def include(package, launch, arguments):
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share(package) / 'launch' / launch)),
            launch_arguments=arguments.items())])

    def d455_container():
        name = 'atd_recording_camera_container'
        container = ComposableNodeContainer(
            name=name, namespace='', package='rclcpp_components',
            executable='component_container', arguments=['--executor-type', 'multi-threaded'],
            output='screen', on_exit=[Shutdown(reason='D455 のセンサー container が終了しました')])
        return container, '/' + name

    defaults = {'vehicle_profile': '/data/results/runs/vehicle/layout.yaml'}
    if camera:
        defaults.update({
            'camera_config': '/data/results/runs/bringup/d455.yaml', 'camera_serial': '',
            'diagnostics_period': '1.0',
            'vehicle_config': str(share('atd_vehicle_description') / 'config/vehicle.yaml'),
            **{key: '' for key in CAMERA_ARGUMENTS},
        })
    if manual:
        defaults.update({
            'config': str(share('atd_web_bridge') / 'config/bridge.yaml'),
            'profile': '/data/results/runs/input/dualsense.yaml',
            'joy_config': str(share('atd_joy') / 'config/joy.yaml'), 'teleop': 'true',
            'teleop_profile': '/data/results/runs/input/teleop.yaml',
            'teleop_config': str(share('atd_teleop') / 'config/teleop.yaml'), 'propo': 'true',
            'pico_config': str(share('atd_vehicle_interface') / 'config/pico.yaml'),
            'pico_serial': '', 'pico_sensor_path': '', 'pico_telemetry_qos_depth': '',
            'rc_config': str(share('atd_rc_input') / 'config/rc.yaml'),
            'rc_profile': '/data/results/runs/input/propo.yaml',
            'recording': 'true', 'recording_profile': 'mapping' if camera else 'inputs', 'recording_config': '',
            'recording_max_cache_bytes': '',
            'recording_stereo_ir_queue_depth': '',
            'recording_stereo_ir_reliability': '',
        })
        if not (autonomous or ftg):
            defaults.update(joy_drive='false' if localization else 'true', joy_drive_port='')
            if not camera and not localization:
                defaults['receiverless'] = 'false'
    if manual_camera or localization or ftg:
        from atd_localization.rpm_calibration import RPM_CALIBRATION_PATH
        defaults['rpm_calibration_path'] = RPM_CALIBRATION_PATH
    if manual_camera:
        defaults['recording_placement'] = 'separate'
    if localization:
        from atd_control.core import LookaheadConfig
        from atd_control.speed import DEFAULT_FEEDFORWARD_PATH, MAP_DRIVE_DEFAULT_SPEED_MPS, PIDConfig
        from atd_localization.gyro_launch import SLAM_CORRECTIONS
        from atd_planning.core import DEFAULT_HORIZON_M
        tuning = ('min_lookahead_m', 'lookahead_time_s', 'max_lookahead_m')
        controller = LookaheadConfig()
        defaults.update(map_id='', results_root='/data/results', engine_dir='', line='raceline',
                        map_correction_source='cuvslam', vgl_frequency='1.0', rpm_pulses_per_meter='',
                        rpm_gyro_topic='/camera/camera/gyro/sample', tracking='gyro_z', gyro_bias_rad_s='',
                        ground_constraint='true', fixed_map_poses='', slam_correction='')
        defaults.update({key: str(getattr(controller, key)) for key in tuning})
        pid = PIDConfig()
        speed_arguments = {'feedforward_path': DEFAULT_FEEDFORWARD_PATH,
                           **{'speed_' + k: str(getattr(pid, k)) for k in ('kp', 'ki', 'kd')}}
        defaults.update(speed_arguments)
    if autonomous:
        defaults.update(auto_drive_port='', max_speed_mps=str(MAP_DRIVE_DEFAULT_SPEED_MPS), joy_modes='false',
                        auto_calibration_path='/data/results/runs/vehicle/auto_drive.yaml')
    ftg_streams = ('enable_infra1', 'enable_infra2', 'enable_depth', 'enable_gyro') if ftg else ()
    if ftg:
        defaults.update({key: 'true' for key in ftg_streams})
        defaults.update(ftg_config='', ftg_depth_preview='false', ftg_depth_filter='false', ftg_vertical_scan='false',
                        ftg_eye_level='false', ftg_floor_imu='false', ftg_emitter='false',
                        ftg_odometry_topic='', ftg_target_speed_mps='', ftg_throttle_max='',
                        ftg_drive_port='', auto_calibration_path='/data/results/runs/vehicle/auto_drive.yaml')
    elif camera:
        defaults['camera_emitter'] = 'false'
    arguments = {key: LaunchConfiguration(key) for key in defaults}
    boolean_choices = ('ground_constraint', 'joy_drive', 'joy_modes', 'receiverless', 'ftg_depth_preview',
                       'ftg_depth_filter', 'ftg_vertical_scan', 'ftg_eye_level', 'ftg_floor_imu')
    actions = [DeclareLaunchArgument(key, default_value=value,
                                     choices=(['true'] if key in ftg_streams else
                                              ['gyro_z', 'visual'] if key == 'tracking' else
                                              ['', 'true', 'false'] if key == 'fixed_map_poses' else
                                              ['', *SLAM_CORRECTIONS] if key == 'slam_correction' else
                                              ['false', 'true', 'alternating'] if key == 'ftg_emitter' or
                                              (manual_camera and key == 'camera_emitter') else
                                              ['false', 'alternating'] if key == 'camera_emitter' else
                                              ['default', 'separate', 'shared'] if key == 'recording_placement' else
                                              ['true', 'false'] if key in boolean_choices else None))
               for key, value in defaults.items()]
    if ftg:
        from atd_bringup.ftg import setup_ftg
        actions.append(OpaqueFunction(function=setup_ftg))
    sensor_target = ''
    if camera:
        camera_args = {'config': arguments['camera_config'], 'serial': arguments['camera_serial'],
                       'diagnostics_period': arguments['diagnostics_period'],
                       'emitter_enabled': arguments['ftg_emitter' if ftg else 'camera_emitter'],
                       **{key: arguments[key] for key in CAMERA_ARGUMENTS}}
        if localization:
            sensor_target = camera_args['target_container'] = '/atd_localization_container'

            def setup_tracking_camera(context):
                if arguments['tracking'].perform(context) == 'visual':
                    return []
                # 保存された D455 設定は変えず、今回の走行だけ gyro/sample を配信する。
                if (arguments['enable_gyro'].perform(context) not in ('', 'true')
                        or arguments['unite_imu_method'].perform(context) not in ('', '0')):
                    raise ValueError('gyro_z には enable_gyro:=true と unite_imu_method:=0 が必要です')
                return [SetLaunchConfiguration('enable_gyro', 'true'),
                        SetLaunchConfiguration('unite_imu_method', '0')]

            actions.append(OpaqueFunction(function=setup_tracking_camera))
        if ftg:
            sensor_target = camera_args['target_container'] = '/atd_ftg_container'
            camera_args.update({key: 'true' for key in ftg_streams})
        if manual_camera:
            from atd_bringup.rpm_odometry import manual_rpm_actions
            sensor_target = LaunchConfiguration('sensor_target_container', default='')

            def start_manual_camera(context):
                rpm_actions, target = manual_rpm_actions(context)
                placement = arguments['recording_placement'].perform(context)
                profile = LaunchConfiguration('recording_profile', default='mapping').perform(context)
                preview = profile in ('stereo_calib', 'stereo_rgb_calib')
                if not target and (preview or placement != 'default' or
                                   arguments['camera_emitter'].perform(context) == 'alternating'):
                    container, target = d455_container()
                    rpm_actions.append(container)
                if target:
                    rpm_actions.append(SetLaunchConfiguration('sensor_target_container', target))
                if placement == 'shared':
                    rpm_actions.append(SetLaunchConfiguration('recording_target_container', target))
                selected_camera_args = {**camera_args, 'target_container': target} if target else camera_args
                if preview:
                    selected_camera_args['calibration_mode'] = profile
                return [*rpm_actions, include('atd_sensors', 'd455.launch.py', selected_camera_args)]

            actions.append(OpaqueFunction(function=start_manual_camera))
        else:
            if not manual:
                container, sensor_target = d455_container()
                actions.append(container)
                camera_args['target_container'] = sensor_target
            actions.append(include('atd_sensors', 'd455.launch.py', camera_args))
        actions.append(include('atd_vehicle_description', 'vehicle.launch.py', {
            'config': arguments['vehicle_config'], 'profile': arguments['vehicle_profile'],
            'target_container': sensor_target}))
    if manual:
        # input.launch.py already owns the only web_bridge instance.
        inputs = {key: arguments[key] for key in INPUT_ARGUMENTS}
        if manual_camera:
            inputs['recording_target_container'] = LaunchConfiguration('recording_target_container', default='')
            inputs['recording_default_stereo_ir_reliability'] = 'reliable'
            inputs['pico_target_container'] = LaunchConfiguration(
                'sensor_target_container', default='/atd_input_container')
        elif sensor_target:
            inputs['pico_target_container'] = sensor_target
        if localization:
            inputs['feedforward_path'] = arguments['feedforward_path']
        if ftg:
            inputs['ftg_tuning'] = 'true'
        if autonomous:
            inputs['drive_tuning'] = 'true'
            inputs['auto_calibration_path'] = arguments['auto_calibration_path']
        actions.append(include('atd_web_bridge', 'input.launch.py', inputs))
        actions.extend(jetson_stats_actions())
    if manual and not (autonomous or ftg):
        joy_drive_params = {'port': ParameterValue(arguments['joy_drive_port'], value_type=str),
                            'serial': ParameterValue(arguments['pico_serial'], value_type=str)}
        if 'receiverless' in arguments:
            joy_drive_params['receiverless'] = ParameterValue(arguments['receiverless'], value_type=bool)
        actions.append(LoadComposableNodes(
            target_container='/atd_input_container',
            condition=IfCondition(AndSubstitution(arguments['teleop'], arguments['joy_drive'])),
            composable_node_descriptions=[ComposableNode(
                package='atd_vehicle_interface', plugin='atd_vehicle_interface::JoyDriveNode',
                name='atd_joy_drive', namespace='/', parameters=[joy_drive_params],
                extra_arguments=[{'use_intra_process_comms': True}])]))
    if localization:
        actions.append(include('atd_localization', 'localization.launch.py',
                               {key: arguments[key] for key in ('map_id', 'results_root', 'engine_dir', 'map_correction_source', 'vgl_frequency',
                                                               'tracking', 'gyro_bias_rad_s', 'ground_constraint', 'fixed_map_poses', 'slam_correction',
                                                               'rpm_pulses_per_meter', 'rpm_calibration_path', 'rpm_gyro_topic')}))
        actions.append(Node(package='atd_localization', executable='vgl_operator_trigger', output='screen'))

        def planning(context):
            if autonomous:
                import json
                from atd_localization.assets import map_metadata, verified_hdmap
                from atd_planning.core import ReferenceLine
                root = arguments['results_root'].perform(context)
                metadata = map_metadata(root, arguments['map_id'].perform(context))
                ReferenceLine.from_document(json.loads(verified_hdmap(root, metadata)), arguments['line'].perform(context))
            config = LookaheadConfig(**{key: float(arguments[key].perform(context)) for key in tuning})
            horizon = max(DEFAULT_HORIZON_M, config.max_lookahead_m)
            params = {key: arguments[key] for key in ('map_id', 'results_root', 'line')}
            params['horizon_m'] = str(horizon)
            if autonomous:
                params['reference_line_topic'] = '/vehicle/drive_tuning'
            return [include('atd_planning', 'planning.launch.py', params)]

        actions.append(OpaqueFunction(function=planning))
        control = {'profile': arguments['vehicle_profile'], **{key: arguments[key] for key in (*tuning, *speed_arguments)}}
        if autonomous:
            control['max_target_speed_mps'] = arguments['max_speed_mps']
            control['drive_tuning'] = 'true'
        actions.append(include('atd_control', 'control.launch.py', control))
    if autonomous:
        auto_params = {key: ParameterValue(arguments[key], value_type=str)
                       for key in ('map_id', 'results_root', 'line', 'auto_calibration_path', 'feedforward_path')}
        auto_params.update(port=ParameterValue(arguments['auto_drive_port'], value_type=str),
                           serial=ParameterValue(arguments['pico_serial'], value_type=str),
                           joy_modes=ParameterValue(arguments['joy_modes'], value_type=bool),
                           drive_tuning=True)
        for key in ('max_speed_mps', *tuning, 'speed_kp', 'speed_ki', 'speed_kd'):
            auto_params[key] = ParameterValue(arguments[key], value_type=float)
        actions.append(Node(package='atd_vehicle_interface', executable='auto_drive', name='atd_auto_drive',
                            output='screen', parameters=[auto_params],
                            on_exit=[Shutdown(reason='自動走行の Pico 出力ノードが終了しました')]))
    profile = ('autonomous' if autonomous else 'localization' if localization else 'ftg' if ftg else
               'joy-drive' if not camera else 'manual' if manual else 'd455')
    return LaunchDescription([*monitoring_actions(profile), *actions])
