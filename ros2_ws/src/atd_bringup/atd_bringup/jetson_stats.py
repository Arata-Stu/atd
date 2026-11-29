"""車載 bringup で NVIDIA の Jetson 診断ノードを起動する。"""

import os
from pathlib import Path


def jetson_stats_actions():
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import DeclareLaunchArgument
    from launch.conditions import IfCondition
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    config = Path(get_package_share_directory('atd_bringup')) / 'config/jetson_stats.yaml'
    actions = [
        DeclareLaunchArgument('jtop', default_value='true', choices=['true', 'false'],
                              description='Jetson Docker のハードウェア診断ノードを起動'),
        DeclareLaunchArgument('jtop_config', default_value=str(config),
                              description='Isaac ROS jtop の parameter YAML'),
    ]
    if os.environ.get('ATD_SERIAL_ACCESS') == '1':
        actions.append(Node(
            package='isaac_ros_jetson_stats', executable='jtop', name='jtop', output='screen',
            condition=IfCondition(LaunchConfiguration('jtop')),
            # apt の ROS 環境と、ホストと揃えた専用 venv の jtop を同時に使う。
            prefix='/opt/atd/jtop/bin/python',
            parameters=[LaunchConfiguration('jtop_config')],
            remappings=[('diagnostics', '/system/jetson/diagnostics')],
        ))
    return actions
