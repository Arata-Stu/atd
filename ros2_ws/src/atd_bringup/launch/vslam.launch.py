"""D455 のカメラ座標系だけで相対移動を追跡する。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from atd_bringup.gazebo_stereo import stereo_tracker
from atd_bringup.jetson_stats import jetson_stats_actions
from atd_bringup.monitor_launch import monitoring_actions
from atd_sensors.profile import DEFAULT_PATH


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])


def setup(context):
    vio = LaunchConfiguration('tracking').perform(context) == 'vio'
    components = [stereo_tracker(
        False, base_frame='camera_link', planar=False, tracking_mode=int(vio),
        imu_frame='camera_imu_optical_frame', imu_frequency=400.0)]
    if LaunchConfiguration('monitoring').perform(context) != 'off':
        components.append(ComposableNode(
            package='atd_localization', plugin='atd_localization::VslamMetrics', name='vslam_metrics',
            extra_arguments=[{'use_intra_process_comms': True}]))
    name = 'atd_vslam_container'
    imu = 'true' if vio else 'false'
    return [
        ComposableNodeContainer(
            name=name, namespace='', package='rclcpp_components', executable='component_container',
            arguments=['--executor-type', 'multi-threaded'], output='screen',
            composable_node_descriptions=components,
            on_exit=[Shutdown(reason='cuVSLAM のコンテナが終了しました')]),
        include('atd_sensors', 'd455.launch.py', target_container='/' + name,
                config=LaunchConfiguration('camera_config'), serial=LaunchConfiguration('camera_serial'),
                enable_infra1='true', enable_infra2='true', infra_profile=LaunchConfiguration('infra_profile'),
                enable_color='false', enable_depth='false', emitter_enabled='false',
                enable_gyro=imu, enable_accel=imu, gyro_fps='400', accel_fps='200',
                unite_imu_method='2' if vio else '0'),
        include('atd_web_bridge', 'bridge.launch.py'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tracking', default_value='vo', choices=['vo', 'vio']),
        DeclareLaunchArgument('infra_profile', default_value='640x480x30',
                              choices=['640x480x30', '640x480x60', '640x480x90']),
        DeclareLaunchArgument('camera_config', default_value=str(DEFAULT_PATH)),
        DeclareLaunchArgument('camera_serial', default_value=''),
        DeclareLaunchArgument('recording', default_value='false', choices=['false']),
        *monitoring_actions(['vslam-', LaunchConfiguration('tracking'), '-', LaunchConfiguration('infra_profile')]),
        *jetson_stats_actions(),
        OpaqueFunction(function=setup),
    ])
