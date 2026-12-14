"""Jetson の入力・記録待機とハードウェア診断を起動する。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from atd_bringup.jetson_stats import jetson_stats_actions


def generate_launch_description():
    from atd_bringup.monitor_launch import monitoring_actions
    input_launch = Path(get_package_share_directory('atd_web_bridge')) / 'launch/input.launch.py'
    return LaunchDescription([
        *monitoring_actions('input'),
        *jetson_stats_actions(),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(input_launch))),
    ])
