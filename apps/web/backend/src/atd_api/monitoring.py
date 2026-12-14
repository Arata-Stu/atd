"""Read-only monitor snapshots. Saved Jetson runs are independent of ROS and the bridge."""
import json
from pathlib import Path, PurePosixPath
import runpy
import shlex
import subprocess
from typing import Literal
import zlib

from fastapi import APIRouter, HTTPException, Query, Request

from .connection import connection
from .jetson_bridge import BridgeUnavailable, gazebo_request, request as bridge_request
from .store import confined

router = APIRouter(prefix='/live/monitoring')
Target = Literal['jetson', 'notebook', 'gazebo']
# Share the exact decoder without importing ROS into the Web venv.
_READER = Path(__file__).resolve().parents[5] / 'ros2_ws/src/atd_web_bridge/atd_web_bridge/monitor_archive.py'
_archive = runpy.run_path(str(_READER))


def _local(store):
    return confined(store.result_root, 'runs/monitoring', exists=False)


@router.get('/status')
def status(request: Request, target: Target = 'jetson'):
    store = request.app.state.store
    if target == 'notebook':
        return _archive['status'](_local(store))
    path = '/live/monitoring/status'
    try:
        result = (gazebo_request(path, 'GET') if target == 'gazebo'
                  else bridge_request(store.connection(), path))
        return dict(result, connected=result.get('frame') is not None)
    except BridgeUnavailable as exc:
        return dict(connected=False, frame=None, message=str(exc))


def _saved(store, target, operation, **params):
    if target != 'jetson':
        try:
            if operation == 'sessions':
                return _archive['sessions'](_local(store), gazebo=target == 'gazebo')
            result = _archive['history'](_local(store), **params)
            if target == 'gazebo' and not result['frame']['profile'].startswith('gazebo'):
                raise ValueError('Gazebo の監視記録を選択してください')
            return result
        except (zlib.error, OverflowError, RecursionError, KeyError, TypeError) as exc:
            raise ValueError('監視記録を読み取れません') from exc
    cfg = connection(store.connection())
    # Do not depend on the Docker/ROS process being alive. Only fixed code is
    # passed to the shell. All variable paths and selections go through stdin.
    root = PurePosixPath(cfg['map_root']).parent / 'runs/monitoring'
    command = ['ssh', '-T', '-C', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
               '-o', 'ConnectTimeout=5', '-p', str(cfg['port']), f"{cfg['user']}@{cfg['host']}",
               'python3 -c ' + shlex.quote(_READER.read_text())]
    query = dict(root=str(root), operation=operation, **params)
    try:
        completed = subprocess.run(command, input=json.dumps(query).encode(),
                                   capture_output=True, timeout=8, check=True)
        if len(completed.stdout) <= 2_097_152:
            result = json.loads(completed.stdout)
            if isinstance(result, dict):
                return result
    except (OSError, subprocess.SubprocessError, ValueError) as exc:
        raise HTTPException(503, 'Jetson の監視記録を取得できません。SSH 接続と地図保存先を確認してください') from exc
    raise HTTPException(502, 'Jetson の監視記録の形式が不正です')


@router.get('/sessions')
def sessions(request: Request, target: Target = 'jetson'):
    return _saved(request.app.state.store, target, 'sessions')


@router.get('/history')
def history(request: Request, session: str = Query(pattern='^[0-9]{8}T[0-9]{6}Z-[a-f0-9]{12}$'),
            index: int = Query(default=0, ge=0, le=2**31 - 1), target: Target = 'jetson'):
    return _saved(request.app.state.store, target, 'history', session=session, index=index)
