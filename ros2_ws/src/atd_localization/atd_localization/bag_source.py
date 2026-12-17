"""bag のセンサー入力を追跡ノードと同じコンテナにロードする。"""
from pathlib import Path


def _gyro_input(bag):
    from atd_mapping.bag_inputs import load_metadata

    topics = load_metadata(bag)['topics_with_message_count']
    for name in ('/camera/camera/gyro/sample', '/camera/camera/imu'):
        for entry in topics:
            topic = entry['topic_metadata']
            if (topic['name'] == name and topic['type'] == 'sensor_msgs/msg/Imu'
                    and entry['message_count'] > 0):
                return name, entry['message_count']
    raise ValueError('gyro_z には /camera/camera/gyro/sample または /camera/camera/imu の '
                     'sensor_msgs/msg/Imu 記録が必要です')


def gyro_topic(bag):
    """角速度だけを使う。両方あれば結合前の D455 ジャイロを優先する。"""
    return _gyro_input(bag)[0]


def check_gyro_publications(bag, selected, initial_connections, counts):
    """再生開始時に購読先があったことと、選択したトピックの全件発行を確認する。"""
    name, expected = _gyro_input(bag)
    if selected != name:
        raise ValueError(f'ジャイロの入力トピックが一致しません。選択 {selected}、記録 {name}')
    if initial_connections.get('imu_intra_readers', 0) < 1:
        raise ValueError(f'{name} のプロセス内購読先がありません')
    actual = counts.get('imu_published')
    if actual != expected:
        raise ValueError(f'{name} の発行数が記録と一致しません。発行 {actual} / 記録 {expected}')


def require_offline_tools():
    from ament_index_python.packages import get_package_share_directory

    # Old installations predate the flag and always included offline tools.
    mode = Path(get_package_share_directory('atd_localization')) / 'offline_tools'
    if mode.is_file() and mode.read_text().strip() == '0':
        raise SystemExit('走行用ビルドでは bag 再生と NDT を省略しています。'
                         'atd build --packages-up-to atd_localization --cmake-args '
                         '-DATD_BUILD_OFFLINE_TOOLS=ON を実行してください。')


def stereo_bag_input(bag, rate, player_name, workflow, *, required_image_readers=2,
                     imu_topic='', depth_topic='', publish_calibration=True, trace_publications=False):
    from launch_ros.descriptions import ComposableNode
    from launch_ros.parameter_descriptions import ParameterValue

    params = {key: workflow[key] for key in ('left_image', 'right_image', 'left_info', 'right_info', 'tf_static')}
    params.update(bag_path=str(bag), player_name=player_name, imu_topic=imu_topic)
    if depth_topic:
        params['depth_topic'] = depth_topic
    return ComposableNode(
        package='atd_localization', plugin='atd_localization::StereoBagInput', name='atd_sensor_bag_input',
        parameters=[{**{k: ParameterValue(v, value_type=str) for k, v in params.items()},
                     'rate': float(rate), 'required_image_readers': required_image_readers,
                     'publish_calibration': publish_calibration, 'trace_publications': trace_publications}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )
