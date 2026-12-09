"""Run the real Depth input and FTG planner, with optional Jetson-side drive."""
import math
from pathlib import Path


DEFAULT_FTG_CONFIG = '/data/results/runs/vehicle/ftg.yaml'
FTG_CONFIG_EXAMPLE = '/workspaces/atd/ros2_ws/src/atd_bringup/config/ftg.example.yaml'


def measured_parameters(path):
    import yaml

    content = yaml.safe_load(path.read_text())
    parameters = {}
    for name in ('/**', 'depth_ftg', '/depth_ftg'):
        if isinstance(content, dict) and name in content:
            parameters.update(content[name]['ros__parameters'])
    keys = ('wheelbase', 'vehicle_length', 'vehicle_width', 'rear_axle_to_rear',
            'rear_axle_height', 'body_height', 'steering_limit', 'speed_tau', 'deceleration')
    invalid = [key for key in keys if type(parameters.get(key)) not in (int, float)
               or not math.isfinite(parameters[key]) or parameters[key] <= 0]
    if invalid:
        raise ValueError(f'FTG 設定 {path} の未設定または不正な項目: {", ".join(invalid)}。実測値を指定してください')
    if parameters.get('base_frame', 'base_link') != 'base_link':
        raise ValueError('FTG 走行の base_frame は base_link を指定してください')
    return {key: float(parameters[key]) for key in keys}


def setup_ftg(context):
    from launch.actions import LogInfo, Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode

    from atd_bringup.rpm_odometry import calibrated_rpm_component
    from atd_localization.rpm_calibration import load_calibration

    def value(key):
        return LaunchConfiguration(key).perform(context)

    config = value('ftg_config')
    odometry = value('ftg_odometry_topic')
    speed_text, throttle_text = value('ftg_target_speed_mps'), value('ftg_throttle_max')
    drive = bool(speed_text or throttle_text)
    actions = []
    if drive:
        if not speed_text or not throttle_text:
            raise ValueError('FTG 走行には ftg_target_speed_mps と ftg_throttle_max を両方指定してください')
        speed, throttle = float(speed_text), float(throttle_text)
        if not (0 < speed <= 1 and .002 <= throttle <= 1):
            raise ValueError('目標車速は 0 超〜1 m/s、スロットル上限は 0.002〜1 を指定してください')
        if odometry or value('propo').lower() != 'true':
            raise ValueError('FTG 走行には標準の RPM＋IMU とプロポ入力が必要です')
        config = config or DEFAULT_FTG_CONFIG
        actions.append(LogInfo(msg=f'FTG 低速走行: 目標 {speed:g} m/s、スロットル上限 {throttle:g}。操作権切替まで待機します。'))
    else:
        actions.append(LogInfo(msg='FTG評価: 目標を計算・配信します。Picoへの走行指令は出しません。'))
    parameters = []
    if config:
        path = Path(config)
        if not path.is_absolute():
            raise ValueError(f'ftg_config にコンテナ内の絶対パスを指定してください。指定値: {config}')
        if not path.is_file():
            raise ValueError(f'FTG 設定ファイルが見つかりません: {path}。'
                             f'既存の実測設定は ftg_config:=絶対パス で指定してください。ひな型: {FTG_CONFIG_EXAMPLE}')
        parameters.append(str(path))
        if drive:
            measured = measured_parameters(path)
            parameters.append({**measured, 'base_frame': 'base_link', 'speed_limit': speed})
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
            nodes.append(calibrated_rpm_component(calibration))
        elif drive:
            raise ValueError('FTG 走行の前に対象 Pico の RPM 校正を保存してください')
        else:
            actions.append(LogInfo(msg='FTG評価: 車速待ち。RPM校正を保存するか ftg_odometry_topic を指定してください。'))
    nodes.append(ComposableNode(package='atd_ftg', plugin='atd_ftg::DepthFTGNode', name='depth_ftg',
        parameters=parameters, remappings=[
            ('~/depth', '/camera/camera/depth/image_rect_raw'),
            ('~/camera_info', '/camera/camera/depth/camera_info'),
            ('~/odometry', odometry),
        ], extra_arguments=intra_process))
    if drive:
        output_calibration = Path(value('auto_calibration_path'))
        if not output_calibration.is_absolute() or not output_calibration.is_file():
            raise ValueError('実測の操舵・ブレーキを含む auto_calibration_path が必要です')
        nodes.append(ComposableNode(package='atd_vehicle_interface', plugin='atd_vehicle_interface::FtgDriveNode',
            name='atd_ftg_drive', parameters=[{
                'port': value('ftg_drive_port'), 'serial': calibration['pico_serial'],
                'auto_calibration_path': str(output_calibration), 'wheelbase': measured['wheelbase'],
                'target_speed_mps': speed, 'throttle_max': throttle,
            }]))
    actions.append(ComposableNodeContainer(name='atd_ftg_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen', composable_node_descriptions=nodes,
        on_exit=[Shutdown(reason='FTG評価 component container が終了しました')]))
    return actions
