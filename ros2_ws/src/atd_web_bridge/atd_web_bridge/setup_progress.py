"""Jetson に保存した走行設定を調べる。ROS の起動・設定変更は行わない。"""
import json
from pathlib import Path
from stat import S_ISREG

import yaml

from atd_control.speed import FeedforwardTable, MAP_DRIVE_MAX_SPEED_MPS
from atd_vehicle_interface.auto_calibration import AutoCalibration, read_calibration_yaml, validate_measurements
from atd_vehicle_layout import profile as vehicle_layout


def _read_step(key, title, path, action, read):
    step = dict(id=key, title=title, state='pending', detail='', action=action)
    try:
        if not S_ISREG(path.stat().st_mode):
            raise ValueError('通常ファイルを指定してください')
        value = read(path)
    except FileNotFoundError:
        step['detail'] = f'{path} は未配置です。'
    except OSError as error:
        step.update(state='unknown', detail=f'{path} を確認できません。{error.strerror}',
                    action='コンテナのマウント先とファイルの読取り権限を確認してください。')
    except (ValueError, TypeError, OverflowError, RecursionError, yaml.YAMLError) as error:
        step['detail'] = f'{path} の設定が不正です。{error}'
    else:
        return step, value
    return step, None


def _vehicle_step(path):
    step, profile = _read_step('vehicle_tf', '前車軸とカメラの車体 TF 設定', path,
                              'Studio の「車両設定」でホイールベースとカメラの取付位置・姿勢を実測値として保存し、カメラ取付 TF を有効にしてください。',
                              vehicle_layout.load)
    if profile is None:
        return step
    missing = []
    if profile['dimensions']['wheelbase']['source'] != 'manual':
        missing.append('ホイールベースの実測値')
    camera = profile['camera']
    if camera['source'] != 'manual' or any(
            v is None for group in ('translation_m', 'rotation_rpy_rad') for v in camera[group].values()):
        missing.append('カメラ位置・姿勢6値の実測値')
    if not camera['enabled']:
        missing.append('カメラ取付 TF の有効化')
    if missing:
        step['detail'] = f'{path} で未設定の項目は「{"」「".join(missing)}」です。'
    else:
        step.update(state='ready', detail=f'{path} に実測のホイールベースとカメラ取付6値が保存されています。',
                    action='設定変更後は停車中に bringup を再起動し、「車両設定」の適用状態を確認してください。')
    return step


def _load_ff(path):
    with path.open(encoding='utf-8') as stream:
        return FeedforwardTable.from_document(json.load(stream))


def _load_measurements(path, normalized=False):
    with path.open(encoding='utf-8') as stream:
        value = read_calibration_yaml(stream)
    validate_measurements(value, normalized=normalized)
    return value


def jetson_checks(results_root=Path('/data/results'), *, vehicle_profile=None, auto_calibration_path=None,
                  feedforward_path=None):
    vehicle = Path(results_root) / 'runs/vehicle'
    layout_path = Path(vehicle_profile or vehicle / 'layout.yaml')
    ff_path = Path(feedforward_path or vehicle / 'throttle_feedforward.json')
    auto_path = Path(auto_calibration_path or vehicle / 'auto_drive.yaml')
    ff, table = _read_step('feedforward', '前進速度のフィードフォワード表', ff_path,
                           f'Studio の「車両校正」で前進 FF 表を採用し、Jetson の {ff_path} に配置してください。', _load_ff)
    raw_bounds = None
    if table is not None:
        raw_bounds = table.forward_raw_bounds(MAP_DRIVE_MAX_SPEED_MPS)
        ff['detail'] = (f'{ff_path} に校正 run {table.run_id} の {len(table.raw)} 点を保存済み。'
                        f'表の速度域は {table.speeds[0]:g}〜{table.speeds[-1]:g} m/s です。')
        if table.normalized:
            ff['detail'] += ' 正規化スロットルを使用します。'
        if raw_bounds is None:
            ff['detail'] += f' 実車の速度上限 {MAP_DRIVE_MAX_SPEED_MPS:g} m/s 以下に使える点がありません。'
            ff['action'] = '実車の速度上限以下で前進を実測し、その速度域を含む FF 表を採用してください。'
        else:
            ff.update(state='ready', action='走行で使う目標速度が、実車の速度上限と表の校正範囲に収まることを確認してください。')
    auto, measurements = _read_step('auto_drive', '操舵・前進出力・制動の校正設定', auto_path,
                                    f'Studio の「車両校正」で操舵・CH2 と PWM の実測対応、ブレーキ量と保持時間を入力し、'
                                    f'生成した YAML を {auto_path} に配置してください。',
                                    lambda path: _load_measurements(path, bool(table and table.normalized)))
    if measurements is not None:
        if table is None:
            auto.update(state=ff['state'], detail=f'{auto_path} の校正値を確認しました。前進 FF 表との照合は未完了です。',
                        action=ff['action'])
        elif raw_bounds is None:
            auto.update(detail=f'{auto_path} の校正値を確認しました。'
                        f'前進 FF 表の最低速度が実車の上限 {MAP_DRIVE_MAX_SPEED_MPS:g} m/s を超えています。', action=ff['action'])
        elif table.normalized:
            auto.update(state='ready', detail=f'{auto_path} の操舵・制動設定と正規化 FF 表を確認しました。',
                        action='Pico の直進位置と ESC 端点を確認し、実車での出力・停止応答を別途確認してください。')
        else:
            try:
                calibration = AutoCalibration.from_document(measurements, table)
            except ValueError as error:
                auto.update(detail=f'{auto_path} と {ff_path} の設定が一致しません。{error}',
                            action='同じ車両の前進 FF 表と実測した CH2 の中立・増減方向を確認してください。')
            else:
                raw, _ = calibration.throttle
                lo, hi = max(raw[0], raw_bounds[0]), min(raw[-1], raw_bounds[1])
                if lo > hi:
                    auto.update(detail=f'{auto_path} の実測 CH2 raw {raw[0]:g}〜{raw[-1]:g} と、'
                                f'実車の速度上限以下で使える FF 表の CH2 raw {raw_bounds[0]:g}〜{raw_bounds[1]:g} が重なりません。',
                                action='FF 表の低速端を含む前進入力で CH2 と ESC PWM を実測し、出力校正を更新してください。')
                else:
                    auto.update(state='ready', detail=f'{auto_path} の校正値と FF 表の CH2 方向を照合しました。'
                                f'実車の速度上限以下で共通する CH2 raw は {lo:g}〜{hi:g} です。',
                                action='使用する舵角・速度に対する校正範囲を確認し、実車での出力・停止応答を別途確認してください。')
    return {'steps': [_vehicle_step(layout_path), ff, auto]}
