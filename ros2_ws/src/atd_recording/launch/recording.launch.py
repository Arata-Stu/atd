"""選択した記録設定で、操作イベントを待つ recorder を起動する。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


def start(context):
    config = LaunchConfiguration('config').perform(context)
    if config:
        path = Path(config)
        if not path.is_absolute():
            raise ValueError('記録設定はコンテナ内の絶対パスで指定してください')
    else:
        profile = LaunchConfiguration('profile').perform(context)
        path = Path(get_package_share_directory('atd_recording')) / 'config' / f'{profile}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'記録設定を読み込めません: {path}')
    overrides = {}
    cache_override = LaunchConfiguration('max_cache_bytes').perform(context)
    if cache_override:
        try:
            cache_bytes = int(cache_override)
        except ValueError:
            raise ValueError('max_cache_bytes は 1〜1073741824 バイトの整数で指定してください') from None
        if not 1 <= cache_bytes <= 1024 ** 3:
            raise ValueError('max_cache_bytes は 1〜1073741824 バイトの整数で指定してください')
        overrides['max_cache_bytes'] = cache_bytes
    ir_depth = LaunchConfiguration('stereo_ir_queue_depth').perform(context)
    if ir_depth:
        if ir_depth not in ('10', '50'):
            raise ValueError('stereo_ir_queue_depth は 10 または 50 を指定してください')
        overrides['stereo_ir_queue_depth'] = int(ir_depth)
    ir_reliability = LaunchConfiguration('stereo_ir_reliability').perform(context)
    if ir_reliability:
        if ir_reliability not in ('best_effort', 'reliable'):
            raise ValueError('stereo_ir_reliability は best_effort または reliable を指定してください')
        overrides['stereo_ir_reliability'] = ir_reliability
    default_reliability = LaunchConfiguration('default_stereo_ir_reliability').perform(context)
    if default_reliability:
        if default_reliability not in ('best_effort', 'reliable'):
            raise ValueError('default_stereo_ir_reliability は best_effort または reliable を指定してください')
        overrides['default_stereo_ir_reliability'] = default_reliability
    parameters = [str(path)]
    if overrides:
        parameters.append(overrides)
    target = LaunchConfiguration('target_container').perform(context)
    if target:
        return [LoadComposableNodes(target_container=target, composable_node_descriptions=[
            ComposableNode(package='atd_recording', plugin='atd_recording::RecordingManager',
                           name='atd_recording_node', namespace='/', parameters=parameters,
                           extra_arguments=[{'use_intra_process_comms': False}])])]
    return [Node(package='atd_recording', executable='atd_recording_node',
                 name='atd_recording_node', parameters=parameters, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='mapping',
                              choices=['mapping', 'calibration', 'inputs', 'stereo_calib', 'stereo_rgb_calib']),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('target_container', default_value=''),
        DeclareLaunchArgument('max_cache_bytes', default_value='',
                              description='録画キャッシュ上限（バイト）。省略時は録画設定を使用。'),
        DeclareLaunchArgument('stereo_ir_queue_depth', default_value='',
                              description='左右 IR 画像の購読深さ（10 または 50）。省略時は録画設定を使用。'),
        DeclareLaunchArgument('stereo_ir_reliability', default_value='',
                              description='左右 IR 画像の購読信頼性（best_effort または reliable）。'),
        DeclareLaunchArgument('default_stereo_ir_reliability', default_value=''),
        OpaqueFunction(function=start),
    ])
