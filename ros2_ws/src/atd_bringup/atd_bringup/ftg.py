"""Run the real Depth input and FTG planner, with optional Jetson-side drive."""
import math
from pathlib import Path


DEFAULT_FTG_CONFIG = '/data/results/runs/vehicle/ftg.yaml'
FTG_CONFIG_EXAMPLE = '/workspaces/atd/ros2_ws/src/atd_bringup/config/ftg.example.yaml'
# Standard ATD car only. Axle height was measured on Dec 4. The two braking
# estimates use the longest time constant and lowest deceleration of Dec 11.
VEHICLE_DEFAULTS = {'rear_axle_height': 0.036, 'speed_tau': 0.057, 'deceleration': 6.3}
LAYOUT_DIMENSIONS = {
    'wheelbase': 'wheelbase', 'vehicle_length': 'body_length', 'vehicle_width': 'body_width',
    'rear_axle_to_rear': 'rear_overhang', 'body_height': 'body_height',
}


def measured_parameters(path, vehicle_profile, output_calibration, *, defaults_used=None, evaluation=False):
    import yaml

    content = yaml.safe_load(path.read_text())
    parameters = {}
    for name in ('/**', 'depth_ftg', '/depth_ftg'):
        if isinstance(content, dict) and name in content:
            parameters.update(content[name]['ros__parameters'])
    if not parameters:
        raise ValueError(f'FTG 設定 {path} に depth_ftg の ros__parameters がありません')
    for key, value in VEHICLE_DEFAULTS.items():
        if parameters.get(key) is None:
            parameters[key] = value
            if defaults_used is not None:
                defaults_used[key] = value
    missing_dimensions = [key for key in LAYOUT_DIMENSIONS if parameters.get(key) is None]
    if missing_dimensions and vehicle_profile and Path(vehicle_profile).is_file():
        from atd_vehicle_layout.profile import load

        dimensions = load(vehicle_profile)['dimensions']
        for key in missing_dimensions:
            field = dimensions[LAYOUT_DIMENSIONS[key]]
            if field['source'] == 'manual':
                parameters[key] = field['value_m']
    if parameters.get('steering_limit') is None and output_calibration.is_file():
        calibration = yaml.safe_load(output_calibration.read_text())
        if isinstance(calibration, dict) and calibration.get('schema') == 'atd.auto_drive.v1':
            steering = calibration.get('steering')
            if isinstance(steering, list) and all(isinstance(point, dict) for point in steering):
                angles = [point.get('angle_deg') for point in steering]
                if (angles and all(type(angle) in (int, float) and -89.99 <= angle <= 89.99 for angle in angles)
                        and min(angles) < 0 < max(angles) and 0 in angles):
                    parameters['steering_limit'] = math.radians(min(-min(angles), max(angles)))
    keys = ('wheelbase', 'vehicle_length', 'vehicle_width', 'rear_axle_to_rear',
            'rear_axle_height', 'body_height', 'steering_limit', 'speed_tau', 'deceleration')
    # Evaluation can still preview the planner without a complete vehicle layout.
    if evaluation:
        for key in keys:
            if parameters.get(key) is None:
                parameters.pop(key, None)
        keys = [key for key in keys if key in parameters]
    invalid = [key for key in keys if type(parameters.get(key)) not in (int, float)
               or not math.isfinite(parameters[key]) or parameters[key] <= 0]
    if invalid:
        raise ValueError(f'FTG 設定 {path} の未設定または不正な項目: {", ".join(invalid)}。実測値を指定してください')
    if parameters.get('base_frame', 'base_link') != 'base_link':
        raise ValueError('FTG 走行の base_frame は base_link を指定してください')
    parameters.update({key: float(parameters[key]) for key in keys})
    return parameters


def setup_ftg(context):
    from launch.actions import LogInfo, SetLaunchConfiguration, Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode

    from atd_bringup.rpm_odometry import calibrated_rpm_component
    from atd_localization.rpm_calibration import load_calibration
    from atd_web_bridge import ftg_tuning

    def value(key):
        return LaunchConfiguration(key).perform(context)

    config = value('ftg_config')
    odometry = value('ftg_odometry_topic')
    speed_text, throttle_text = value('ftg_target_speed_mps'), value('ftg_throttle_max')
    drive = bool(speed_text or throttle_text)
    actions = []
    eye_level = value('ftg_eye_level') == 'true'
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
        if not config and Path(DEFAULT_FTG_CONFIG).is_file():
            config = DEFAULT_FTG_CONFIG
    parameters = []
    defaults_used = {}
    if config:
        path = Path(config)
        if not path.is_absolute():
            raise ValueError(f'ftg_config にコンテナ内の絶対パスを指定してください。指定値: {config}')
        if not path.is_file():
            raise ValueError(f'FTG 設定ファイルが見つかりません: {path}。'
                             f'既存の実測設定は ftg_config:=絶対パス で指定してください。ひな型: {FTG_CONFIG_EXAMPLE}')
        if drive or path == Path(DEFAULT_FTG_CONFIG):
            output_calibration = Path(value('auto_calibration_path'))
            measured = measured_parameters(path, value('vehicle_profile'), output_calibration,
                                           defaults_used=defaults_used, evaluation=not drive)
            if drive:
                measured['speed_limit'] = speed
                # Only an explicit launch choice may select eye-level driving.
                measured['eye_level'] = eye_level
            else:
                missing = [key for key in (*LAYOUT_DIMENSIONS, 'steering_limit') if key not in measured]
                if missing:
                    actions.append(LogInfo(msg=f'FTG評価でシミュレーションの既定値を使う項目: {", ".join(missing)}'))
            parameters.append({**measured, 'base_frame': 'base_link'})
        else:
            parameters.append(str(path))
    else:
        defaults_used.update(VEHICLE_DEFAULTS)
        parameters.append(dict(defaults_used))
        actions.append(LogInfo(msg='FTG評価: ftg.yaml がないため他の寸法と操舵角はシミュレーションの既定値です。'))
    if defaults_used:
        values = '、'.join(f'{key}={value}' for key, value in defaults_used.items())
        note = (' 制動特性の既定値は ESC 再校正前の推定です。実車で停止距離を確認してください。'
                if 'speed_tau' in defaults_used or 'deceleration' in defaults_used else '')
        actions.append(LogInfo(msg=f'FTG 標準車両の既定値を使用します。{values}。{note}'))

    saved = ftg_tuning.load()
    if saved is not None:
        parameters.append({'ftg_tuning': saved})
        actions.append(LogInfo(msg=f'FTG 調整値を読み込みました {ftg_tuning.PATH} {saved}'))

    if eye_level:
        parameters.append({'depth_filter': True, 'vertical_scan': True, 'eye_level': True})
        mode = '低速走行' if drive else '評価'
        actions.append(LogInfo(msg=f'FTG 目線スキャン（{mode}）。光学中心の上下20 mmで進路を選び、'
                                   '車体干渉は全高で検査します。低い障害物が欠測すると見逃す可能性があります。'))
    elif value('ftg_vertical_scan') == 'true':
        parameters.append({'depth_filter': True, 'vertical_scan': True})
        actions.append(LogInfo(msg='FTG 高さ方向の集約を有効化。単一フレームの床面推定、近傍判定と方位別の最近点を使います。'))
    elif value('ftg_depth_filter') == 'true':
        parameters.append({'depth_filter': True})
        actions.append(LogInfo(msg='FTG 試験設定を有効化。孤立欠測の近傍判定と床面推定を経路計画に使います。'))
    emitter = {'true': 'ON', 'false': 'OFF', 'alternating': '交互（IR は OFF、Depth は ON）'}[value('ftg_emitter')]
    if value('ftg_emitter') != 'alternating':
        for key in ('infra_profile', 'depth_profile'):
            if not value(key):
                actions.append(SetLaunchConfiguration(key, '640x480x30'))
    actions.append(LogInfo(msg=f'FTG D455 IR エミッター起動要求 {emitter}（今回のみ）'))
    imu_floor = value('ftg_floor_imu') == 'true'
    if imu_floor:
        if value('enable_accel') not in ('', 'true') or value('unite_imu_method') not in ('', '0'):
            raise ValueError('床面比較には enable_accel:=true と unite_imu_method:=0 が必要です')
        # Executed before the camera include. Keep saved camera settings unchanged.
        actions.extend([SetLaunchConfiguration('enable_accel', 'true'),
                        SetLaunchConfiguration('unite_imu_method', '0'),
                        LogInfo(msg='床面比較用に D455 の加速度とジャイロを別々に取得します。停車中の観測専用です。')])
        parameters.append({'floor_imu': True})
    if imu_floor or value('ftg_depth_preview') == 'true':
        parameters.append({'depth_preview': True})
        actions.append(LogInfo(msg='FTG Depth 可視化有効。間引き画像を最大 5 Hz で観測用にコピーします。'))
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
        ] + ([('~/accel', '/camera/camera/accel/sample'),
              ('~/gyro', '/camera/camera/gyro/sample')] if imu_floor else []), extra_arguments=intra_process))
    if drive:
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
        on_exit=[Shutdown(reason='FTG component container が終了しました')]))
    return actions
