"""Run the real Depth input and FTG planner without writing to the vehicle."""
from pathlib import Path


def setup_ftg(context):
    from launch.actions import LogInfo, Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode
    from launch_ros.parameter_descriptions import ParameterValue

    from atd_localization.rpm_calibration import load_calibration

    def value(key):
        return LaunchConfiguration(key).perform(context)

    config = value('ftg_config')
    odometry = value('ftg_odometry_topic')
    actions = [LogInfo(msg='FTG評価: 目標を計算・配信します。Picoへの走行指令は出しません。')]
    parameters = []
    if config:
        path = Path(config)
        if not path.is_absolute() or not path.is_file():
            raise ValueError('ftg_config にコンテナ内の実在する絶対パスを指定してください')
        parameters.append(str(path))
    else:
        actions.append(LogInfo(msg='FTG評価: シミュレーション既定寸法・減速値を使用します。実測設定は ftg_config で指定してください。'))

    nodes = []
    intra_process = [{'use_intra_process_comms': True}]
    if not odometry:
        odometry = '/localization/rpm_imu/odom'
        calibration_path = value('rpm_calibration_path')
        calibration = load_calibration(calibration_path) if calibration_path else None
        if calibration:
            serial = value('pico_serial')
            if serial and serial != calibration['pico_serial']:
                raise ValueError('pico_serial と RPM 校正ファイルの Pico シリアルが一致しません')
            nodes.append(ComposableNode(package='atd_localization', plugin='atd_localization::RpmImuOdometry',
                name='rpm_imu_ekf', parameters=[{'pulses_per_meter': calibration['rpm_pulses_per_meter'],
                    'pico_serial': ParameterValue(calibration['pico_serial'], value_type=str)}],
                extra_arguments=intra_process))
        else:
            actions.append(LogInfo(msg='FTG評価: 車速待ち。RPM校正を保存するか ftg_odometry_topic を指定してください。'))
    nodes.append(ComposableNode(package='atd_ftg', plugin='atd_ftg::DepthFTGNode', name='depth_ftg',
        parameters=parameters, remappings=[
            ('~/depth', '/camera/camera/depth/image_rect_raw'),
            ('~/camera_info', '/camera/camera/depth/camera_info'),
            ('~/odometry', odometry),
        ], extra_arguments=intra_process))
    actions.append(ComposableNodeContainer(name='atd_ftg_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen', composable_node_descriptions=nodes,
        on_exit=[Shutdown(reason='FTG評価 component container が終了しました')]))
    return actions
