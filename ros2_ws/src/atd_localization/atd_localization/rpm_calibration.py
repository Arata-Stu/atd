"""Persistent forward-distance calibration shared by the Jetson bridge and EKF launch."""
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

RPM_CALIBRATION_PATH = '/data/results/runs/vehicle/rpm_calibration.json'
COUNTER_MODULUS = 2**32


def measured_scale(pulses, distance_m):
    if type(pulses) is not int or not 0 < pulses < COUNTER_MODULUS:
        raise ValueError('開始・終了間の RPM パルス数が正である必要があります')
    if type(distance_m) not in (int, float) or not 0 < distance_m < math.inf:
        raise ValueError('実測距離 [m] を正の有限値で入力してください')
    scale = pulses / distance_m
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('換算値が計算範囲外です')
    return scale


def load_calibration(path):
    try:
        with Path(path).open(encoding='utf-8') as stream:
            value = json.load(stream)
    except FileNotFoundError:
        return None
    if (not isinstance(value, dict) or value.get('version') != 1
            or not isinstance(value.get('pico_serial'), str) or not value['pico_serial']):
        raise ValueError(f'RPM 校正ファイルの形式が不正です: {path}')
    scale = measured_scale(value.get('pulses'), value.get('distance_m'))
    if type(value.get('rpm_pulses_per_meter')) not in (int, float) or value['rpm_pulses_per_meter'] != scale:
        raise ValueError(f'RPM 校正ファイルの換算値が一致しません: {path}')
    return value


def save_calibration(path, serial, pulses, distance_m):
    value = dict(version=1, pico_serial=serial, pulses=pulses, distance_m=distance_m,
                 rpm_pulses_per_meter=measured_scale(pulses, distance_m))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(value, stream, allow_nan=False)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return value
