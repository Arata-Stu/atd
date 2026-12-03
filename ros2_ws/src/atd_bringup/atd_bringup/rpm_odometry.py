"""Compose the calibrated Pico and D455 odometry component."""
from atd_localization.rpm_calibration import load_calibration


def calibrated_rpm_component(calibration):
    from launch_ros.descriptions import ComposableNode
    from launch_ros.parameter_descriptions import ParameterValue

    return ComposableNode(package='atd_localization', plugin='atd_localization::RpmImuOdometry',
                          name='rpm_imu_ekf', parameters=[{
                              'pulses_per_meter': calibration['rpm_pulses_per_meter'],
                              'pico_serial': ParameterValue(calibration['pico_serial'], value_type=str),
                          }], extra_arguments=[{'use_intra_process_comms': True}])


def manual_rpm_actions(context):
    from launch.actions import LogInfo, Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import ComposableNodeContainer

    path = LaunchConfiguration('rpm_calibration_path').perform(context)
    if not path or LaunchConfiguration('propo').perform(context) == 'false':
        return [], ''
    try:
        calibration = load_calibration(path)
    except (OSError, ValueError) as error:
        return [LogInfo(msg=f'RPM EKF は起動しません。校正を確認してください: {error}')], ''
    if calibration is None:
        return [], ''
    serial = LaunchConfiguration('pico_serial').perform(context)
    if serial and serial != calibration['pico_serial']:
        return [LogInfo(msg='RPM EKF は起動しません。pico_serial と RPM 校正のシリアルが一致しません')], ''
    container = ComposableNodeContainer(
        name='atd_manual_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[calibrated_rpm_component(calibration)],
        on_exit=[Shutdown(reason='手動走行の D455・RPM EKF container が終了しました')])
    return [container], '/atd_manual_container'
