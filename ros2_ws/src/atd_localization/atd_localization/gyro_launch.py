"""実車と再生で同じ Gyro Z コンポーネントを解決する。"""
import math
import os
from pathlib import Path

# 地図を使う Gyro Z ＋ cuVSLAM の起動と bag 検証で共通。
SLAM_CORRECTIONS = ('legacy', 'A', 'B', 'C', 'D')
DEFAULT_SLAM_CORRECTION = 'legacy'


def gyro_environment():
    legacy = Path(os.environ.get('ATD_PROJECT_DIR', '/workspaces/atd')) / '.cache/planar_vo/build'
    root = Path(os.environ.get('ATD_PLANAR_VO_DIR', legacy))
    prefix = root / 'gyro_z'
    # 旧版は未宣言の ROS パラメータを無視して常に地面拘束・地図固定を使う。
    info = root / 'build-info'
    if (not (prefix / 'lib/libatd_gyro_z.so').is_file() or not info.is_file()
            or 'tracking_options=1' not in info.read_text().splitlines()):
        raise ValueError('追跡設定に対応した Gyro Z 版が必要です。ホストで atd dev --build を実行してください')
    return {'AMENT_PREFIX_PATH': str(prefix) + os.pathsep + os.environ.get('AMENT_PREFIX_PATH', '')}


def bias_parameters(bias):
    if not bias:
        return dict(estimate_start_bias=True)
    value = float(bias)
    if not math.isfinite(value):
        raise ValueError('gyro_bias_rad_s には有限値を指定してください')
    return dict(estimate_start_bias=False, gyro_bias_rad_s=value)
