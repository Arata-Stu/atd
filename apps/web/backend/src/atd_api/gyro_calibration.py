"""カメラ校正のジャイロ計測。候補は Notebook に保存し、機器や VO の設定は変更しない。"""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal

from fastapi import APIRouter, Request
from pydantic import BaseModel, ConfigDict, Field

from atd_processing.gyro_calibration import NS, combine, measure, samples, window_stats
from .live_input import call
from .manual_drive_replay import recording
from .store import atomic_json, confined, identifier, new_run_id, read_json

router = APIRouter(prefix='/camera-calibration/gyro')


class Choice(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)


class Bag(Choice):
    bag: str = Field(min_length=1)
    edge: Literal['start', 'end']
    seconds: int = Field(strict=True, ge=1, le=60)
    offset_s: float = Field(ge=0, le=86400)


class Capture(Choice):
    session: str = Field(pattern='^[a-f0-9]{64}$')
    start_ns: str = Field(pattern='^[1-9][0-9]{0,18}$')
    seconds: int = Field(strict=True, ge=1, le=8)


class Selection(Choice):
    measurement_id: str
    indices: list[int] = Field(min_length=1, max_length=60)
    stationary: bool = Field(strict=True, default=False)
    save: bool = Field(strict=True, default=False)


def storage(store, key, *, exists=True):
    return confined(store.state_root, 'gyro-measurements/' + identifier(key) + '.json', exists=exists)


def results(store):
    return confined(store.result_root, 'runs/camera_calibration/gyro', exists=False)


def keep(store, data, start, seconds, source, **details):
    key = new_run_id('imu')
    obj = dict(measurement_id=key, source=source, **details, **measure(data, start, seconds))
    atomic_json(storage(store, key, exists=False), obj)
    return obj


def observed(request):
    response = call(request, '/camera/gyro')
    data = response.get('window')
    if not data:
        return None, None, response.get('message') or 'D455 ジャイロの受信を待っています'
    instance = response.get('identity', {}).get('instance_id')
    if not instance or not data.get('session') or not data.get('frame') or not data.get('topic'):
        raise ValueError('D455 または接続先の識別情報がありません。Jetson bridge を確認してください')
    token = [instance, data['session'], data['topic'], data['frame'], data['rotation']]
    session = hashlib.sha256(json.dumps(token, allow_nan=False).encode()).hexdigest()
    return data, session, ''


@router.get('/live')
def preview(request: Request):
    data, session, message = observed(request)
    if data is None:
        return dict(session=None, message=message, latest_ns=None, available_s=0., latest=None, serial=None)
    series = samples(data)
    t = series[0]
    available = int(t[-1]-t[0])/NS
    latest = window_stats(series, int(t[-1])+1-NS, 0) if available >= 1. else None
    return dict(session=session, latest_ns=str(t[-1]), available_s=available, message='',
                latest=latest, serial=data.get('serial'))


@router.post('/live')
def capture(request: Request, choice: Capture):
    data, session, message = observed(request)
    if data is None or choice.session != session:
        raise ValueError(message or '観測先、配信または静的 TF が変化しました。再度計測してください')
    anchor = int(choice.start_ns)
    # 観測開始時に確認した標本は含めない。過去の滞留分や時刻の外挿を禁止する。
    stamps = samples(data)[0]
    if anchor not in stamps:
        raise ValueError('計測開始時刻が受信範囲にありません。再度計測してください')
    if anchor + choice.seconds * NS > int(stamps[-1]):
        raise ValueError('指定時間分のジャイロを受信できていません')
    return keep(request.app.state.store, data, anchor+1, choice.seconds, 'Live', session=session)


@router.post('/bag')
def bag(request: Request, choice: Bag):
    source = recording(request.app.state.store, choice.bag)
    payload = dict(choice.model_dump(), bag=source.bag, resource=source.resource)
    return request.app.state.jobs.start('gyro_extract', payload, ['record:' + source.bag, 'gyro-extract'],
                                        'ジャイロ校正 · ' + source.bag)


def extract(store, task, payload):
    source = recording(store, payload['bag'])
    if source.resource != payload['resource']:
        raise ValueError('抽出開始前に bag が変更されました')
    helper = Path(__file__).resolve().parents[3] / 'processing/atd_processing/gyro_bag.py'
    with TemporaryDirectory() as work:
        output = Path(work) / 'gyro.json'
        task.run(['/usr/bin/python3', str(helper), str(source.directory), payload['edge'],
                  str(payload['offset_s']), str(payload['seconds']), str(output)], ros=True)
        data = read_json(output)
    if 'error' in data:
        raise ValueError(data['error'])
    if recording(store, source.bag).resource != source.resource:
        raise ValueError('抽出中に bag が変更されました')
    task.check()
    result = keep(store, data, int(data['start_ns']), payload['seconds'], source.bag,
                  edge=payload['edge'], offset_s=payload['offset_s'], resource=source.resource,
                  first_gyro_ns=data['first_gyro_ns'], last_gyro_ns=data['last_gyro_ns'])
    return dict(measurement_id=result['measurement_id'], accepted=sum(not w['issues'] for w in result['windows']))


@router.get('/measurements/{key}')
def measurement(request: Request, key: str):
    return read_json(storage(request.app.state.store, key))


@router.post('/fit')
def fit(request: Request, selection: Selection):
    store = request.app.state.store
    data = read_json(storage(store, selection.measurement_id))
    indices = sorted(set(selection.indices))
    if (len(indices) != len(selection.indices) or indices[0] < 0 or indices[-1] >= len(data['windows'])):
        raise ValueError('重複のない有効な計測区間を選んでください')
    selected = [data['windows'][i] for i in indices]
    stats = combine(selected)
    if not selection.save:
        return dict(stats=stats)
    if not selection.stationary:
        raise ValueError('車体が静止していたことを確認してください')
    if stats['issues']:
        raise ValueError('校正候補を保存できません。' + '、'.join(stats['issues']))
    key = new_run_id('gyro')
    summary = dict(id=key, source=data['source'], serial=data['serial'], stats=stats,
                   start_ns=selected[0]['first_ns'], end_ns=selected[-1]['last_ns'])
    document = dict(schema='atd-gyro-calibration-v1', summary=summary, measurement=data,
                    stats=stats, indices=indices, stationary=True, bias_rad_s=stats['mean'][2])
    atomic_json(confined(results(store), key + '.json', exists=False), document)
    return dict(summary=summary, stats=stats)


@router.get('/results')
def history(request: Request):
    root = results(request.app.state.store)
    return [read_json(confined(root, path.name))['summary']
            for path in sorted(root.glob('*_gyro_*.json'), reverse=True) if not path.name.startswith('.')]


@router.get('/results/{key}')
def candidate(request: Request, key: str):
    store = request.app.state.store
    result = read_json(confined(results(store), identifier(key) + '.json'))
    # 中間データを削除した後も、候補に保存した窓別統計から再選別できるようにする。
    data = result['measurement']
    path = storage(store, data['measurement_id'], exists=False)
    if not path.exists():
        atomic_json(path, data)
    return result
