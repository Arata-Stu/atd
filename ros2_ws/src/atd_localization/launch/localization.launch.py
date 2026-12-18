"""Shared ATD stereo localization for a live camera or isolated bag clock."""
import atexit
import math
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from atd_mapping.capture_config import component_configuration
from atd_localization.assets import prepare_runtime
from atd_localization.gyro_launch import DEFAULT_SLAM_CORRECTION, SLAM_CORRECTIONS, bias_parameters, gyro_environment
from atd_localization.bag_source import stereo_bag_input
from atd_localization.rpm_calibration import load_calibration


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    clock = value('use_sim_time').lower()
    if clock not in ('true', 'false'):
        raise ValueError('use_sim_time に true / false を指定してください')
    sim_time = clock == 'true'
    bag = value('replay_bag')
    if bag and not sim_time:
        raise ValueError('bag のセンサー入力には use_sim_time:=true が必要です')
    gazebo_imu_frequency = value('gazebo_imu_frequency')
    if gazebo_imu_frequency and not sim_time:
        raise ValueError('Gazebo の統合 IMU にはシミュレーション時刻が必要です')
    gyro = value('tracking') == 'gyro_z'
    source = value('map_correction_source')
    planar = value('ground_constraint') == 'true'
    fixed = value('fixed_map_poses')
    if fixed and (not gyro or source != 'cuvslam'):
        raise ValueError('fixed_map_poses は gyro_z と cuvslam の組み合わせでのみ指定できます')
    correction = value('slam_correction')
    if correction and (not gyro or source != 'cuvslam'):
        raise ValueError('slam_correction は gyro_z と cuvslam の組み合わせでのみ指定できます')
    bias = value('gyro_bias_rad_s')
    if bias and not gyro:
        raise ValueError('gyro_bias_rad_s は gyro_z のときに有限値を指定してください')
    if gazebo_imu_frequency and gyro:
        raise ValueError('Gazebo の VIO と Gyro Z は同時に指定できません')
    bias_params = bias_parameters(bias) if gyro else {}
    env = {}
    imu = '/camera/camera/imu' if gazebo_imu_frequency else ''
    if gyro:
        from atd_localization.bag_source import gyro_topic
        imu = gyro_topic(bag) if bag else '/camera/camera/gyro/sample'
        env = gyro_environment()
    frequency = float(value('vgl_frequency'))
    work = tempfile.TemporaryDirectory(prefix='atd-localization-')
    try:
        assets = prepare_runtime(value('results_root'), value('map_id'), value('engine_dir'), work.name,
                                 map_correction_source=source)
    except BaseException:
        work.cleanup()
        raise
    # Keep this invocation's checked map copy for the lifetime of the launch process.
    atexit.register(work.cleanup)
    workflow = assets['workflow']
    tracking = component_configuration(Path(get_package_share_directory('atd_mapping')) / 'config', workflow,
        assets['map_dir'], assets['map_root'], assets['model_dir'], assets['config_dir'],
        namespace='/localization', use_sim_time=sim_time, capture_visualization=value('visualize_landmarks') == 'true',
        map_correction_source=source, vgl_frequency=frequency)
    params = tracking['parameters']['cuvslam']
    params.update(enable_ground_constraint_in_odometry=planar, enable_ground_constraint_in_slam=planar)
    if gazebo_imu_frequency:
        params.update(tracking_mode=1, imu_frame='camera_gyro_optical_frame',
                      calibration_frequency=float(gazebo_imu_frequency))
        tracking['remaps']['cuvslam'].append(('visual_slam/imu', '/camera/camera/imu'))
    if gyro:
        params.update(**bias_params, slam_max_map_size=assets['gyro_map_limit'])
        if source == 'cuvslam':
            params['slam_correction'] = correction or DEFAULT_SLAM_CORRECTION
            params['fixed_map_poses'] = fixed != 'false'
        tracking['remaps']['cuvslam'].append(('visual_slam/imu', imu))
    nodes = []
    for kind, package, plugin, name in (
        ('cuvslam', 'isaac_ros_cuvslam', 'nvidia::isaac_ros::visual_slam::VisualSlamNode', 'visual_slam'),
        ('vgl', 'isaac_ros_visual_global_localization',
         'nvidia::isaac_ros::visual_global_localization::VisualGlobalLocalizationNode', 'visual_global_localization'),
    ):
        if kind == 'cuvslam' and gyro:
            package, plugin = 'atd_gyro_z', 'atd_vo::GyroNode'
        nodes.append(ComposableNode(package=package, plugin=plugin, name=name,
                                    parameters=[tracking['parameters'][kind]], remappings=tracking['remaps'][kind],
                                    extra_arguments=[{'use_intra_process_comms': True}]))
    scale = value('rpm_pulses_per_meter')
    model_speed = value('gazebo_model_speed') == 'true'
    calibration_path = value('rpm_calibration_path')
    calibration = load_calibration(calibration_path) if calibration_path and not (scale or sim_time) else None
    if calibration:
        scale = str(calibration['rpm_pulses_per_meter'])
        print(f"ATD RPM EKF: {scale} pulses/m, Pico {calibration['pico_serial']} ({calibration_path})", flush=True)
    if model_speed and (scale or not sim_time):
        raise ValueError('Gazebo 車速は模擬時刻で使用し、実車 RPM と同時指定できません')
    if scale or model_speed:
        params = dict(gyro_topic=value('rpm_gyro_topic'), use_sim_time=sim_time)
    if scale:
        pulses = float(scale)
        if not math.isfinite(pulses) or pulses <= 0:
            raise ValueError('rpm_pulses_per_meter には実測した正のパルス数/mを指定してください')
        params['pulses_per_meter'] = pulses
        if calibration:
            params['pico_serial'] = ParameterValue(calibration['pico_serial'], value_type=str)
    if model_speed:
        params['model_speed_topic'] = '/atd/gazebo/model_speed'
    if scale or model_speed:
        nodes.append(ComposableNode(package='atd_localization', plugin='atd_localization::RpmImuOdometry',
                                    name='rpm_imu_ekf', parameters=[params],
                                    extra_arguments=[{'use_intra_process_comms': True}]))
    if bag:
        nodes.append(stereo_bag_input(bag, value('replay_rate'), value('replay_player_name'), workflow,
                                     imu_topic=imu,
                                     trace_publications=value('trace_publications') == 'true'))
    # ROS launch parses scalar strings as YAML by default (IDs such as "001" must keep their type).
    monitor = {key: ParameterValue(assets[key], value_type=str) for key in ('map_id', 'map_sha256', 'hdmap_sha256')}
    monitor.update({key: ParameterValue(workflow[key], value_type=str) for key in (
        'base_frame', 'left_info', 'right_info', 'left_frame', 'right_frame')})
    monitor.update(map_correction_source=source,
                   simulation_freshness=ParameterValue(LaunchConfiguration('simulation_freshness'), value_type=bool),
                   allow_sparse_tf=ParameterValue(LaunchConfiguration('allow_sparse_tf'), value_type=bool),
                   use_sim_time=sim_time, image_height=assets['input_shape'][2], image_width=assets['input_shape'][3])
    tracking_label = f'VIO (IMU {gazebo_imu_frequency} Hz)' if gazebo_imu_frequency else ('6DoF + Gyro Z' if gyro else 'VO')
    print(f"ATD localization map={assets['map_id']} engine={assets['model_dir']} "
          f"stereo={assets['input_shape'][2:]} tracking={tracking_label} ground={planar} map→odom={source}",
          flush=True)
    return [
        Node(package='atd_localization', executable='localization_monitor', name='atd_localization_monitor',
             output='screen', parameters=[monitor], on_exit=[Shutdown(reason='自己位置推定の監視が終了しました')]),
        ComposableNodeContainer(name='atd_localization_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen', additional_env=env, composable_node_descriptions=nodes,
            on_exit=[Shutdown(reason='自己位置推定 component container が終了しました')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_id'), DeclareLaunchArgument('results_root', default_value='/data/results'),
        DeclareLaunchArgument('engine_dir', default_value=''), DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map_correction_source', default_value='cuvslam', choices=['cuvslam', 'vgl']),
        DeclareLaunchArgument('tracking', default_value='gyro_z', choices=['gyro_z', 'visual']),
        DeclareLaunchArgument('ground_constraint', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('fixed_map_poses', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('slam_correction', default_value='', choices=['', *SLAM_CORRECTIONS]),
        DeclareLaunchArgument('gyro_bias_rad_s', default_value=''),
        DeclareLaunchArgument('vgl_frequency', default_value='1.0'),
        DeclareLaunchArgument('rpm_pulses_per_meter', default_value=''),
        DeclareLaunchArgument('rpm_calibration_path', default_value=''),
        DeclareLaunchArgument('gazebo_model_speed', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('rpm_gyro_topic', default_value='/camera/camera/gyro/sample'),
        DeclareLaunchArgument('replay_bag', default_value=''),
        DeclareLaunchArgument('replay_rate', default_value='1.0'),
        DeclareLaunchArgument('replay_player_name', default_value='atd_validation_player'),
        DeclareLaunchArgument('trace_publications', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('visualize_landmarks', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gazebo_imu_frequency', default_value='', choices=['', '200', '400']),
        DeclareLaunchArgument('simulation_freshness', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('allow_sparse_tf', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
