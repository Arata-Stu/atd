"""保存地図なしで車体またはカメラの相対移動を追跡する。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from atd_bringup.gazebo_stereo import stereo_remappings, stereo_tracker
from atd_bringup.jetson_stats import jetson_stats_actions
from atd_bringup.monitor_launch import monitoring_actions
from atd_localization.gyro_launch import bias_parameters, gyro_environment
from atd_sensors.profile import DEFAULT_PATH


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])


def setup(context):
    mode = LaunchConfiguration('tracking').perform(context)
    ground = LaunchConfiguration('ground_constraint').perform(context)
    bias = LaunchConfiguration('gyro_bias_rad_s').perform(context)
    vehicle = mode in ('gyro_z', 'visual')
    gyro, vio = mode == 'gyro_z', mode == 'vio'
    if ground and not vehicle:
        raise ValueError('地面拘束の指定には車体基準の gyro_z / visual が必要です')
    if bias and not gyro:
        raise ValueError('gyro_bias_rad_s は gyro_z 専用です')
    planar = vehicle and ground != 'false'
    env = {}
    if gyro:
        env = gyro_environment()
        tracker = ComposableNode(
            package='atd_gyro_z', plugin='atd_vo::GyroNode', name='visual_slam',
            parameters=[dict(camera_optical_frames=['camera_infra1_optical_frame', 'camera_infra2_optical_frame'],
                             enable_ground_constraint_in_odometry=planar, **bias_parameters(bias))],
            remappings=[('visual_slam/imu', '/camera/camera/gyro/sample'), *stereo_remappings()],
            extra_arguments=[{'use_intra_process_comms': True}])
    else:
        tracker = stereo_tracker(
            False, base_frame='base_link' if vehicle else 'camera_link', planar=planar, tracking_mode=int(vio),
            imu_frame='camera_imu_optical_frame', imu_frequency=400.0)
    components = [tracker]
    if LaunchConfiguration('monitoring').perform(context) != 'off':
        components.append(ComposableNode(
            package='atd_localization', plugin='atd_localization::VslamMetrics', name='vslam_metrics',
            extra_arguments=[{'use_intra_process_comms': True}]))
    name = 'atd_vslam_container'
    frames = [include('atd_vehicle_description', 'vehicle.launch.py', target_container='/' + name)] if vehicle else []
    return [
        ComposableNodeContainer(
            name=name, namespace='', package='rclcpp_components', executable='component_container',
            arguments=['--executor-type', 'multi-threaded'], output='screen',
            composable_node_descriptions=components, additional_env=env,
            on_exit=[Shutdown(reason='cuVSLAM のコンテナが終了しました')]),
        include('atd_sensors', 'd455.launch.py', target_container='/' + name,
                config=LaunchConfiguration('camera_config'), serial=LaunchConfiguration('camera_serial'),
                enable_infra1='true', enable_infra2='true', infra_profile=LaunchConfiguration('infra_profile'),
                enable_color='false', enable_depth='false', emitter_enabled='false',
                enable_gyro='true' if gyro or vio else 'false', enable_accel='true' if vio else 'false',
                gyro_fps='400', accel_fps='200', unite_imu_method='2' if vio else '0'),
        *frames,
        include('atd_web_bridge', 'bridge.launch.py'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tracking', default_value='vo', choices=['vo', 'vio', 'gyro_z', 'visual']),
        DeclareLaunchArgument('ground_constraint', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('gyro_bias_rad_s', default_value=''),
        DeclareLaunchArgument('infra_profile', default_value='640x480x30',
                              choices=['640x480x30', '640x480x60', '640x480x90']),
        DeclareLaunchArgument('camera_config', default_value=str(DEFAULT_PATH)),
        DeclareLaunchArgument('camera_serial', default_value=''),
        DeclareLaunchArgument('recording', default_value='false', choices=['false']),
        *monitoring_actions(['vslam-', LaunchConfiguration('tracking'), '-', LaunchConfiguration('infra_profile')]),
        *jetson_stats_actions(),
        OpaqueFunction(function=setup),
    ])
