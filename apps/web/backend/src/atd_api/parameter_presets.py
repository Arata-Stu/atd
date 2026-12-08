"""Notebook に保存する、接続先・ROS node ごとのパラメータの組み合わせ。"""
from __future__ import annotations

import math
import re
from typing import Literal
import uuid

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, ConfigDict, Field

from .store import atomic_json, confined, read_json

router = APIRouter(prefix='/live/parameter-presets')
Target = Literal['jetson', 'gazebo']


class NewPreset(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    name: str = Field(min_length=1, max_length=120)
    node: str
    values: dict


def validate_preset(node, values, target):
    if not isinstance(node, str) or not re.fullmatch(r'(/[a-zA-Z_][a-zA-Z0-9_]*)+', node):
        raise ValueError('対象 node の完全名を指定してください')
    if target == 'gazebo' and node != '/atd_gazebo_control':
        raise ValueError('Gazebo の制御ノードを指定してください')
    if not isinstance(values, dict) or not 1 <= len(values) <= 64:
        raise ValueError('対象パラメータを1〜64件指定してください')
    if 'operator_paused' in values:
        raise ValueError('停車・再開の操作はプリセットに含められません')
    for name, value in values.items():
        if not name or name.strip() != name:
            raise ValueError('パラメータ名が不正です')
        elements = value if isinstance(value, list) else [value]
        kinds = set()
        for element in elements:
            kind = type(element)
            if kind not in (bool, str, int, float):
                raise ValueError('ROS のスカラー値または一次元配列を指定してください')
            if kind is int and not -(2**63) <= element < 2**63:
                raise ValueError('整数は ROS の int64 範囲で指定してください')
            if kind is float and not math.isfinite(element):
                raise ValueError('有限値を指定してください')
            kinds.add(float if kind is int else kind)
        if len(kinds) > 1:
            raise ValueError('配列の要素の型を揃えてください')


def preset_path(store, target):
    return confined(store.state_root, f'parameter-presets-{target}.json', exists=False)


def load(path):
    return read_json(path) if path.exists() else []


@router.get('')
def list_presets(request: Request, target: Target):
    return {'items': load(preset_path(request.app.state.store, target))}


@router.post('')
def save_preset(request: Request, body: NewPreset, target: Target):
    validate_preset(body.node, body.values, target)
    name = body.name.strip()
    if not name:
        raise ValueError('プリセット名を指定してください')
    store = request.app.state.store
    path = preset_path(store, target)
    with store.lock(path.name):
        items = load(path)
        if any(item['name'].casefold() == name.casefold() for item in items):
            raise ValueError('同じ名前のプリセットがあります。別の名前で保存してください')
        preset = dict(id=uuid.uuid4().hex, target=target, node=body.node, name=name, values=body.values)
        atomic_json(path, [*items, preset])
    return preset


@router.delete('/{preset_id}')
def delete_preset(request: Request, preset_id: str, target: Target):
    store = request.app.state.store
    path = preset_path(store, target)
    with store.lock(path.name):
        items = load(path)
        remaining = [item for item in items if item['id'] != preset_id]
        if len(remaining) == len(items):
            raise HTTPException(status_code=404, detail='対象のプリセットが見つかりません')
        atomic_json(path, remaining)
    return {'deleted': True}
