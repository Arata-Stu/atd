"""D455 camera calibration. Only observation and local candidate archives, no camera writes."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from typing import Literal

from fastapi import APIRouter, Request
from pydantic import BaseModel, ConfigDict, Field

from .jobs import ROS_SETUP
from .live_input import call
from .manual_drive_replay import recording
from .store import atomic_json, confined, identifier, new_run_id, read_json

router = APIRouter(prefix='/camera-calibration')
Mode = Literal['stereo_calib', 'stereo_rgb_calib']
RUN = ['ros2', 'run', 'atd_sensors', 'd455_camera_workbench']


class Bag(BaseModel):
    mode: Mode
    bag: str


class View(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    points: dict[str, list[tuple[float, float]]]
    stamps: dict[str, str]


class Selection(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    reference: str
    mode: Mode
    frames: list[View] = Field(min_length=12, max_length=120)
    square: float = Field(gt=0, le=1000)
    compare: str = ''
    source: str = Field(max_length=512)
    save: bool = False


def folder(store):
    return confined(store.result_root, 'runs/camera_calibration/studio', exists=False)


def group_key(data):
    serial = data['sdk'].get('serial')
    if not serial:
        raise ValueError('個体番号がないため出荷時基準を登録できません')
    sizes = {k: v['size'] for k, v in data['info'].items()}
    return hashlib.sha256(json.dumps([serial, sizes], sort_keys=True).encode()).hexdigest()


def freeze(store, frame):
    """Preserve each distinct reference and never update the first per camera and stream layout."""
    data = {k: frame[k] for k in ('mode', 'info', 'sdk')}
    serial = data['sdk'].get('serial')
    sizes = {k: v['size'] for k, v in data['info'].items()}
    if serial and any(data['sdk']['cameras'][key]['size'] != size for key, size in sizes.items()):
        raise ValueError('SDK と配信画像の解像度が異なります')
    digest = hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
    root = folder(store)
    with store.lock('d455-reference'):
        ref = confined(root, 'reference-' + digest + '.json', exists=False)
        if not ref.exists():
            atomic_json(ref, data)
        first, factory = digest, None
        if serial:
            key = group_key(data)
            confirmed = confined(root, 'factory-' + key + '.json', exists=False)
            if confirmed.exists():
                factory = read_json(confirmed)['reference']
            path = confined(root, 'first-' + key + '.json', exists=False)
            if not path.exists():
                atomic_json(path, dict(reference=digest))
            first = read_json(path)['reference']
    return dict(reference=digest, first=first, factory=factory, serial=serial, sizes=sizes)


@router.get('/live')
def live(request: Request):
    value = call(request, '/camera/calibration')
    frame = value.get('frame')
    if frame:
        frame.update(freeze(request.app.state.store, frame))
    return value


@router.post('/bag')
def bag(request: Request, choice: Bag):
    source = recording(request.app.state.store, choice.bag)
    return request.app.state.jobs.start('camera_extract', dict(mode=choice.mode, bag=source.bag,
        resource=source.resource), ['record:' + source.bag, 'camera-extract'], 'カメラ校正 · ' + source.bag)


def extract(store, task, payload):
    source = recording(store, payload['bag'])
    if source.resource != payload['resource']:
        raise ValueError('bag が変更されました')
    with TemporaryDirectory() as work:
        output = Path(work) / 'frames.json'
        task.run([*RUN, '--bag', str(source.directory), '--mode', payload['mode'], '--output', str(output)])
        data = read_json(output)
    if recording(store, source.bag).resource != source.resource:
        raise ValueError('抽出中に bag が変更されました')
    task.check()
    key = new_run_id('board')
    data.update(freeze(store, data), bag=source.bag)
    atomic_json(confined(store.state_root, f'camera-frames/{key}.json', exists=False), data)
    return dict(frames_id=key, accepted=len(data['frames']))


@router.get('/frames/{key}')
def frames(request: Request, key: str):
    return read_json(confined(request.app.state.store.state_root, 'camera-frames/' + identifier(key) + '.json'))


def reference(store, key):
    return read_json(confined(folder(store), 'reference-' + identifier(key) + '.json'))


class Confirmation(BaseModel):
    unchanged: Literal[True]


@router.post('/reference/{key}/factory')
def confirm_factory(request: Request, key: str, confirmation: Confirmation):
    store = request.app.state.store
    original = reference(store, key)
    path = confined(folder(store), 'factory-' + group_key(original) + '.json', exists=False)
    with store.lock('d455-reference'):
        if path.exists() and read_json(path)['reference'] != key:
            raise ValueError('この個体・画像構成には既に出荷時基準があります。上書きはできません')
        if not path.exists():
            atomic_json(path, dict(reference=key, provenance='operator_confirmed_unchanged'))
    return dict(factory=key)


@router.get('/reference/{key}')
def download_reference(request: Request, key: str):
    return reference(request.app.state.store, key)


@router.get('/results')
def history(request: Request):
    root = folder(request.app.state.store)
    return [read_json(confined(root, p.name))['summary'] for p in sorted(root.glob('*_fit_*.json'), reverse=True)
            if not p.name.startswith('.')]


def candidate(store, key):
    return read_json(confined(folder(store), identifier(key) + '.json'))


@router.get('/results/{key}')
def download_result(request: Request, key: str):
    result = candidate(request.app.state.store, key)
    if 'summary' not in result:
        raise ValueError('カメラ校正候補を指定してください')
    return result


def calculate(payload):
    env = dict(os.environ)
    venv = env.pop('VIRTUAL_ENV', None)
    if venv:
        env['PATH'] = os.pathsep.join(p for p in os.get_exec_path(env) if Path(p) != Path(venv) / 'bin')
        env.pop('PYTHONPATH', None)
    try:
        p = subprocess.run(['bash', '-c', ROS_SETUP + 'exec "$@"', 'atd-camera', *RUN],
                           env=env, input=json.dumps(payload), capture_output=True, text=True, timeout=90)
    except subprocess.TimeoutExpired as exc:
        raise ValueError('校正計算がタイムアウトしました。採用枚数を減らしてください') from exc
    if p.returncode:
        raise ValueError(p.stderr.strip()[-800:] or 'Notebook で atd_sensors をビルドしてください')
    return json.loads(p.stdout)


@router.post('/fit')
def fit(request: Request, selection: Selection):
    store = request.app.state.store
    original = reference(store, selection.reference)
    eyes = ['infra1', 'infra2'] + (['color'] if selection.mode == 'stereo_rgb_calib' else [])
    if not set(eyes) <= set(original['info']):
        raise ValueError('基準に必要な CameraInfo がありません')
    seen = set()
    for frame in selection.frames:
        for eye in eyes:
            stamp = frame.stamps.get(eye, '')
            if not stamp.isdecimal() or len(stamp) > 20 or int(stamp) <= 0 or (eye, stamp) in seen:
                raise ValueError('画像時刻が重複または不正です')
            seen.add((eye, stamp))
            if abs(int(stamp) - int(frame.stamps['infra1'])) > (12_000_000 if eye == 'color' else 1_000_000):
                raise ValueError('画像の時刻差が大きすぎます')
            points = frame.points.get(eye, [])
            w, h = original['info'][eye]['size']
            if len(points) != 54 or any(not (0 <= x < w and 0 <= y < h) for x, y in points):
                raise ValueError('9×6 の内点が揃っていません')
    args = selection.model_dump(exclude={'compare', 'save'})
    args.update(info={eye: original['info'][eye] for eye in eyes}, sdk=original['sdk'])
    linked = freeze(store, original)
    first, factory = linked['first'], linked['factory']
    if factory and factory not in (first, selection.reference):
        args['factory'] = reference(store, factory)
    compare = {}
    if first != selection.reference:
        args['initial'] = reference(store, first)
    if selection.compare:
        past = candidate(store, selection.compare)
        if ('summary' not in past or not original['sdk'].get('serial') or past['summary']['mode'] != selection.mode or
                past['summary']['serial'] != original['sdk'].get('serial') or
                any(past['candidate']['cameras'][k]['size'] != args['info'][k]['size'] for k in eyes)):
            raise ValueError('同じモード・個体・解像度の結果を選んでください')
        compare['past'] = past['candidate']
    result = calculate(dict(args, compare=compare))
    if selection.save:
        key = new_run_id('fit')
        summary = dict(id=key, source=selection.source, mode=selection.mode, serial=original['sdk'].get('serial'),
                       count=len(selection.frames), reference=selection.reference, first=first, factory=factory,
                       sizes={k: args['info'][k]['size'] for k in eyes})
        atomic_json(confined(folder(store), key + '.json', exists=False),
                    dict(summary=summary, inputs=args, compared_to=selection.compare, **result))
        result['summary'] = summary
    return result
