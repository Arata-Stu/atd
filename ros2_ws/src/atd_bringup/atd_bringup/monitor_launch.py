"""Start observation before the first component container is spawned."""
from datetime import datetime, timezone
import json
from pathlib import Path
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

    session = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ-') + uuid.uuid4().hex[:12]
    reserve, limits = configuration(value('monitoring_config'))
    environment = dict(ATD_MONITORING=mode, ATD_MONITORING_SESSION=session,
                       ATD_MONITORING_LIMITS=json.dumps(limits, separators=(',', ':')),
                       ATD_MONITORING_DISCOVERY='1' if value('monitoring_discovery') == 'true' else '0')
    environment.update(launch_environment(mode))
    return [
        *(SetEnvironmentVariable(key, val) for key, val in environment.items()),
        Node(package='atd_bringup', executable='communication_monitor', output='screen',
             arguments=[value('monitoring_profile'), str(reserve)]),
    ]
