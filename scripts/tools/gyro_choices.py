"""Jetson 上の Web 校正結果を bringup の選択肢にする。ホストの標準ライブラリのみ使用。"""
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys


def choice(path):
    if path.is_symlink() or not re.fullmatch(r'[A-Za-z0-9_-]+', path.stem):
        return None
    try:
        doc = json.loads(path.read_text())
        meta, data, stats = doc['summary'], doc['measurement'], doc['stats']
        bias, serial = doc['bias_rad_s'], meta['serial']
        indices = doc['indices']
        if (doc['schema'] != 'atd-gyro-calibration-v1' or doc['stationary'] is not True
                or meta['id'] != path.stem or stats != meta['stats'] or stats['issues']
                or not serial or not re.fullmatch(r'[0-9]+', serial) or serial != data['serial']
                or data['coordinate_frame'] != 'base_link' or data['units'] != 'rad/s'
                or not indices or any(type(i) is not int or i < 0 for i in indices)
                or indices != sorted(set(indices)) or type(bias) not in (int, float)
                or not math.isfinite(bias) or bias != stats['mean'][2]):
            return None
        windows = [data['windows'][i] for i in indices]
        count = sum(w['count'] for w in windows)
        if (count != stats['count'] or any(w['issues'] or w['count'] <= 0 for w in windows)
                or not math.isclose(sum(w['count'] * w['mean'][2] for w in windows) / count,
                                    bias, abs_tol=1e-12)):
            return None
        when = datetime.fromtimestamp(meta['start_ns'] / 1e9).strftime('%Y-%m-%d %H:%M')
        temp = stats['asic_c']
        temperature = '温度不明' if temp is None else f'{temp:.1f} ℃'
        return f'{serial},{bias}\t保存校正 · {when} · S/N {serial} · {temperature} · {bias:+.8f} rad/s'
    except (OSError, TypeError, KeyError, IndexError, ValueError, OverflowError):
        return None


if __name__ == '__main__':
    for file in sorted(Path(sys.argv[1]).glob('*_gyro_*.json'), reverse=True):
        row = choice(file)
        if row:
            print(row)
