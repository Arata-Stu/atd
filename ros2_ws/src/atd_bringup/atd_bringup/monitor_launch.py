"""Start observation before the first component container is spawned."""
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import re
import uuid

MODES = ('off', 'light', 'diagnostic', 'trace')


def monitoring_actions(profile):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    config = Path(get_package_share_directory('atd_bringup')) / 'config/monitoring.yaml'
    return [
        DeclareLaunchArgument('monitoring', default_value='off', choices=list(MODES)),
        DeclareLaunchArgument('monitoring_config', default_value=str(config)),
        DeclareLaunchArgument('monitoring_profile', default_value=profile),
        DeclareLaunchArgument('monitoring_discovery', default_value='false', choices=['false', 'true']),
        OpaqueFunction(function=start_monitoring),
    ]


def start_monitoring(context):
    from launch.substitutions import LaunchConfiguration

    def value(key):
        return LaunchConfiguration(key).perform(context)

    mode = value('monitoring')
    if mode == 'off':
        return []
    from launch.actions import SetEnvironmentVariable
    from launch_ros.actions import Node
    from .monitor_transport import launch_environment
    from .monitor import configuration

    profile = value('monitoring_profile')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', profile):
        raise ValueError('監視プロファイル名が不正です')
    stamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    session = f'{stamp}_{profile}_{mode}_{uuid.uuid4().hex[:12]}'
    reserve, limits = configuration(value('monitoring_config'))
    environment = dict(ATD_MONITORING=mode, ATD_MONITORING_SESSION=session,
                       ATD_MONITORING_LIMITS=json.dumps(limits, separators=(',', ':')),
                       ATD_MONITORING_DISCOVERY='1' if value('monitoring_discovery') == 'true' else '0')
    environment.update(launch_environment(mode))
    return [
        *(SetEnvironmentVariable(key, val) for key, val in environment.items()),
        Node(package='atd_bringup', executable='communication_monitor', output='screen',
             arguments=[profile, str(reserve)]),
    ]
