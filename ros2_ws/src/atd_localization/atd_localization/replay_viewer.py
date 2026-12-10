"""再生用の RViz を指定した ROS domain で起動する。"""
import os
from pathlib import Path
import shutil
import subprocess


def start_rviz(domain, *, config_name='fixed_map_replay.rviz', use_sim_time=True, environment=None, log=None):
    environment = os.environ if environment is None else environment
    if not (environment.get('DISPLAY') or environment.get('WAYLAND_DISPLAY')):
        raise ValueError('RViz の画面出力先がありません。Notebook のデスクトップから atd dev を起動してください')
    if not shutil.which('rviz2', path=environment.get('PATH')):
        raise ValueError('コンテナに rviz2 が見つかりません')

    from ament_index_python.packages import get_package_share_directory

    config = Path(get_package_share_directory('atd_localization')) / 'config' / config_name
    if not config.is_file():
        raise ValueError(f'RViz 設定がありません: {config}。atd-build --packages-up-to atd_localization を実行してください')
    return subprocess.Popen(['rviz2', '-d', str(config), '--ros-args', '-p',
                             'use_sim_time:=' + ('true' if use_sim_time else 'false'), '-r', '__node:=rviz2'],
                            env=dict(environment, ROS_DOMAIN_ID=str(domain), ROS_STATIC_PEERS=''),
                            stdin=subprocess.DEVNULL, stdout=log,
                            stderr=subprocess.STDOUT if log is not None else None, start_new_session=True)
