"""Jetson の FTG 調整専用。車両校正や速度制御の設定とは分離する。"""
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time

import yaml


PATH = Path('/data/results/runs/vehicle/ftg_tuning.yaml')
FIELDS = ('side_mm', 'longitudinal_mm', 'wall_mm', 'candidates', 'step_mm')
RANGES = ((20, 120, 1), (35, 150, 1), (100, 600, 1), (21, 41, 2), (20, 35, 5))
NODE = '/depth_ftg'


def valid(values):
    return (isinstance(values, list) and len(values) == len(FIELDS)
            and all(type(v) is int and low <= v <= high and (v-low) % step == 0
                    for v, (low, high, step) in zip(values, RANGES)))


def load():
    if not PATH.exists():
        return None
    try:
        data = yaml.safe_load(PATH.read_text())
        if isinstance(data, dict) and set(data) == set(FIELDS):
            values = [data[name] for name in FIELDS]
            if valid(values):
                return values
    except yaml.YAMLError as error:
        raise ValueError(f'{PATH} を解析できません') from error
    raise ValueError(f'{PATH} の FTG 調整値が不正です')


def save(values):
    if not valid(values):
        raise ValueError('FTG 調整値が範囲外です')
    PATH.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile('w', dir=PATH.parent, delete=False) as file:
        temp = Path(file.name)
        try:
            yaml.safe_dump(dict(zip(FIELDS, values)), file, sort_keys=False)
            file.flush()
            os.fsync(file.fileno())
            os.replace(temp, PATH)
        finally:
            temp.unlink(missing_ok=True)


def operate(bridge, body):
    if (not bridge.settings.get('ftg_tuning') or bridge.identity['environment'] != 'jetson'
            or body.get('instance_id') != bridge.identity['instance_id']):
        raise ValueError('FTG 接続先が変わりました。再接続してください')
    op = body.get('operation')
    if op not in ('compare', 'apply', 'save', 'load') or set(body) != {'operation', 'instance_id', 'current', 'draft'}:
        raise ValueError('FTG 調整の要求が不正です')
    current, draft = body['current'], body['draft']
    if not valid(current) or not valid(draft):
        raise ValueError('FTG 調整値が範囲外です')
    sample = bridge.ftg_status(bridge.get_clock().now().nanoseconds * 1e-9)
    if not sample or (sample.get('current') or {}).get('tuning') != current:
        raise ValueError('新しい FTG 判定と現在値を確認してください')
    items = bridge.parameters(NODE, ['ftg_tuning'])['items']
    if len(items) != 1 or items[0]['value'] != current:
        raise ValueError('FTG 設定が変更されました。最新の判定を待ってください')
    if op == 'load':
        values = load()
        if values is None:
            raise ValueError('保存済みの FTG 設定がありません')
        return dict(values=values)
    if op == 'save':
        if draft != current:
            raise ValueError('適用済みの FTG 設定だけを保存できます')
        save(current)
    else:
        values = ({'ftg_compare': [*draft, time.monotonic_ns()]} if op == 'compare'
                  else {'ftg_tuning': draft, 'ftg_compare': []})
        result = bridge.apply_parameters(NODE, values, preset=True)
        if not result['applied']:
            raise ValueError('FTG 設定の読戻しが一致しません。最新の判定を確認してください')
    return dict(values=draft)
