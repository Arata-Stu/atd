"""計測した操舵・前進入力の対応を Rev6 HOST 指令に変換する。"""
from bisect import bisect_left
from dataclasses import dataclass
import json
import math
from pathlib import Path

import yaml

from atd_control.speed import FeedforwardTable, MAP_DRIVE_MAX_SPEED_MPS


def _number(value, lo, hi, field):
    if type(value) not in (int, float) or not lo <= value <= hi:
        raise ValueError(f'{field} は {lo}〜{hi} の数値を指定してください')
    return float(value)


def _points(doc, key, xfield, xrange, yfield, yrange):
    points = doc.get(key)
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError(f'{key} に実測点を指定してください')
    xs, ys = [], []
    for point in points:
        if not isinstance(point, dict):
            raise ValueError(f'{key} の実測点が不正です')
        x = _number(point.get(xfield), *xrange, xfield)
        y = _number(point.get(yfield), *yrange, yfield)
        if not y.is_integer() or (xfield == 'ch2_raw' and not x.is_integer()):
            raise ValueError(f'{key} の PWM パルス幅と S.BUS raw は整数で指定してください')
        xs.append(x)
        ys.append(y)
    if not all(a < b for a, b in zip(xs, xs[1:])):
        raise ValueError(f'{key} は {xfield} の昇順で指定してください')
    if not (all(a < b for a, b in zip(ys, ys[1:])) or all(a > b for a, b in zip(ys, ys[1:]))):
        raise ValueError(f'{key} の {yfield} が単調に変化していません')
    return tuple(xs), tuple(ys)


def _interpolate(curve, x, field):
    xs, ys = curve
    _number(x, xs[0], xs[-1], field)
    hi = max(1, bisect_left(xs, x))
    weight = (x - xs[hi-1]) / (xs[hi] - xs[hi-1])
    return ys[hi-1] + weight * (ys[hi] - ys[hi-1])


def forward_calibration(points):
    raw, esc = _points(dict(forward_throttle=points), 'forward_throttle', 'ch2_raw', (0, 2047), 'esc_us', (1000, 1500))
    if 1500 not in (esc[0], esc[-1]):
        raise ValueError('前進校正には中立の ESC PWM 1500 µs が必要です')
    return raw, esc


def forward_command(curve, raw, forward_us):
    esc = _interpolate(curve, raw, '前進校正の CH2 raw')
    if type(forward_us) is not int or not 1000 <= forward_us < 1500 or esc < forward_us:
        raise ValueError('前進校正の ESC PWM が前進端〜中立の範囲外です')
    return (1500. - esc) / (1500. - forward_us)


def throttle_minimum(doc):
    if 'throttle' not in doc:
        return .032, .032
    limits = doc['throttle']
    if not isinstance(limits, dict) or set(limits) != {'reference_forward_us', 'start_min', 'sustain_min'}:
        raise ValueError('throttle の校正項目を確認してください')
    ref = limits['reference_forward_us']
    if type(ref) is not int or not 1000 <= ref < 1500:
        raise ValueError('計測時の前進端は 1000〜1499 µs の整数を指定してください')
    start = _number(limits['start_min'], .002, 1., 'start_min')
    sustain = _number(limits['sustain_min'], .002, start, 'sustain_min')
    span = 1500 - ref
    for value in (start, sustain):
        delta = round(value * 1000) * span // 1000
        if not delta or math.ceil(delta * 1000 / span) / 1000 != value:
            raise ValueError('発進・維持下限は 1 µs 刻みの PWM から換算してください')
    return start, sustain


def validate_measurements(doc, *, normalized=False):
    if not isinstance(doc, dict) or doc.get('schema') != 'atd.auto_drive.v1':
        raise ValueError('実測した atd.auto_drive.v1 の校正ファイルを指定してください')
    angles, servo = _points(doc, 'steering', 'angle_deg', (-89.99, 89.99), 'servo_us', (1000, 2000))
    if 0. not in angles or not angles[0] < 0 < angles[-1]:
        raise ValueError('操舵には右・直進（0度）・左の実測点が必要です')
    throttle = () if normalized else forward_calibration(doc.get('forward_throttle'))
    level = _number(doc.get('brake_level'), 0, 1, 'brake_level')
    if round(level * 1000) < 2:
        raise ValueError('brake_level が Rev6 のパルス幅分解能を下回っています')
    hold = _number(doc.get('brake_hold_s'), .1, 2., 'brake_hold_s')
    return (tuple(math.radians(angle) for angle in angles), servo), throttle, level, hold, throttle_minimum(doc)


@dataclass(frozen=True)
class AutoCalibration:
    steering: tuple
    throttle: tuple
    table: FeedforwardTable
    brake_level: float
    brake_hold_s: float
    minimum: tuple[float, float] = (.032, .032)

    @classmethod
    def from_document(cls, doc, table):
        steering, throttle, level, hold, minimum = validate_measurements(doc, normalized=table.normalized)
        if table.normalized:
            return cls(steering, throttle, table, level, hold, minimum)
        raw, esc = throttle
        neutral_index = 0 if table.direction > 0 else -1
        if esc[neutral_index] != 1500:
            raise ValueError('前進校正の中立 1500 µs と FF 表の CH2 増減方向が一致しません')
        if any((count - raw[neutral_index]) * table.direction <= 0 for count in table.raw):
            raise ValueError('FF 表にプロポの中立または後退側の CH2 値があります')
        return cls(steering, throttle, table, level, hold, minimum)

    def commands(self, steering_rad, speed_status, *, max_speed_mps, straight_us=None, forward_min_us=1000):
        """同じ FF 表で生成された前進出力のみ許可。実測点間で線形補間する。"""
        if (not speed_status.valid or not speed_status.has_speeds or
                getattr(speed_status, 'normalized', False) != self.table.normalized or
                (speed_status.calibration_run_id, speed_status.proposal_sha256) !=
                (self.table.run_id, self.table.proposal_sha256)):
            raise ValueError('速度制御が無効か、起動時に採用した FF 表と異なります')
        limit = _number(max_speed_mps, 0., MAP_DRIVE_MAX_SPEED_MPS, '地図走行の速度上限 [m/s]')
        if not 0 < speed_status.target_speed_mps <= limit:
            raise ValueError('前進目標速度が低速上限を超えたか停止目標です')
        expected_ff = self.table.interpolate(speed_status.target_speed_mps)
        unit = 'throttle' if self.table.normalized else 'raw'
        measured_ff = getattr(speed_status, 'feedforward_' + unit, None)
        if (expected_ff is None or type(measured_ff) not in (float, int)
                or not math.isclose(expected_ff, measured_ff, rel_tol=1e-10)):
            raise ValueError('目標速度に対応する校正済み FF 値が一致しません')
        low, high = sorted((self.table.outputs[0], self.table.outputs[-1]))
        output = _number(getattr(speed_status, 'calculated_' + unit, None), low, high, '速度制御の出力')
        bounds = self.table.forward_bounds(limit)
        if bounds is None:
            raise ValueError('低速上限と FF 表の校正速度域が重なりません')
        output = min(max(output, bounds[0]), bounds[1])
        servo = _interpolate(self.steering, steering_rad, '等価前輪舵角 [rad]')
        if straight_us is not None:
            servo += _number(straight_us, 1000, 2000, '直進 PWM') - _interpolate(self.steering, 0., '直進')
            _number(servo, 1000, 2000, '直進補正後の操舵 PWM')
        if not self.table.normalized:
            output = forward_command(self.throttle, output, forward_min_us)
        start, sustain = self.minimum
        threshold = sustain if getattr(speed_status, 'estimated_speed_mps', 0.) > .05 else start
        return (servo - 1500.) / 500., output if output >= threshold else 0.


class _CalibrationLoader(yaml.SafeLoader):
    # PyYAML と起動時の yaml-cpp で異なる校正値を採用しないよう重複キーを拒否する。
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError('車両校正 YAML に同じキーが複数あります')
        return result


def read_calibration_yaml(text):
    try:
        return yaml.load(text, Loader=_CalibrationLoader)
    except (yaml.YAMLError, RecursionError) as error:
        raise ValueError('車両校正 YAML を解析できません') from error


def load_calibration(path, feedforward_path):
    try:
        with Path(feedforward_path).open(encoding='utf-8') as f:
            table = FeedforwardTable.from_document(json.load(f))
        with Path(path).open(encoding='utf-8') as f:
            return AutoCalibration.from_document(read_calibration_yaml(f), table)
    except (OSError, RecursionError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'前進用の実車校正を読み込めません。{exc}') from exc
