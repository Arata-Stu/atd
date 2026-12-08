"""Notebook の保存資産と Jetson bridge のセットアップ状況を個別に照会する。"""
from pathlib import Path
import sys

from fastapi import APIRouter, Request

from . import jetson_bridge
from .connection import connection as checked_connection


router = APIRouter(prefix='/setup/progress')


@router.get('/notebook')
def notebook(request: Request, map_id: str | None = None):
    # atd-web のカレントディレクトリに依存せず、ホスト CLI と同じ判定を使う。
    repo = str(Path(__file__).resolve().parents[5])
    if repo not in sys.path:
        sys.path.insert(0, repo)
    from tools.setup_progress.notebook import notebook_progress
    store = request.app.state.store
    return notebook_progress(store.record_root, store.result_root, map_id)


@router.get('/jetson')
def jetson(request: Request):
    try:
        connection = checked_connection(request.app.state.store.connection())
        report = jetson_bridge.request(connection, '/setup/progress')
        steps = report.get('steps')
        if (report['identity'].get('environment') != 'jetson' or not isinstance(steps, list) or not steps
                or any(not isinstance(step, dict) or step.get('state') not in ('ready', 'pending', 'unknown')
                       or any(not isinstance(step.get(key), str) for key in ('id', 'title', 'detail', 'action'))
                       for step in steps)):
            raise jetson_bridge.BridgeUnavailable('Jetson のセットアップ進捗の応答形式を確認してください')
    except (jetson_bridge.BridgeUnavailable, OSError, ValueError, TypeError) as error:
        return dict(host='jetson', available=False, detail=str(error), steps=[])
    return dict(host='jetson', available=True, detail=f"接続先 {connection['user']}@{connection['host']}", steps=steps)
