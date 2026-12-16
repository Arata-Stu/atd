"""Live observations and input/role configuration; no driving commands."""
from __future__ import annotations

from fastapi import APIRouter, HTTPException, Query, Request

from .jetson_bridge import BridgeUnavailable, gazebo_request, request as bridge_request
from .parameter_presets import validate_preset
from . import line_history

router = APIRouter()


def call(request: Request, path: str, method: str = 'GET', body: dict | None = None):
    target = request.query_params.get('target', 'jetson')
    if target not in ('jetson', 'gazebo'):
        raise HTTPException(status_code=422, detail='観測先は jetson または gazebo を選んでください')
    if target == 'gazebo' and path not in ('/live/status', '/live/parameters'):
        raise HTTPException(status_code=422, detail='この操作は Gazebo に対応していません')
    try:
        if target == 'gazebo':
            return gazebo_request(path, method, body)
        return bridge_request(request.app.state.store.connection(), path, method, body)
    except BridgeUnavailable as exc:
        if method == 'GET' and path == '/esc/status':
            return {'connected': False, 'enabled': False, 'trial': None, 'message': str(exc)}
        if method == 'GET' and path == '/recording/status':
            return {'connected': False, 'status': None, 'message': str(exc),
                    'availability': {'bridge': 'disconnected', 'status': 'missing'}}
        if method == 'GET' and path.endswith('/status'):
            status = {'connected': False, 'device_connected': False, 'ready': False,
                      'pose': None, 'velocity': None, 'raw': None, 'normalized': None,
                      'status': None, 'configuring': None,
                      'board': None, 'input': None, 'rc_valid': False,
                      'message': str(exc), 'availability': {'bridge': 'disconnected'}}
            if path == '/input/status':
                status['drive_monitor'] = dict(joy=None, board=None, joy_reason=str(exc), board_reason=str(exc))
            if path == '/live/status':
                status['auto_drive'] = None
            return status
        raise HTTPException(status_code=503, detail=str(exc)) from exc


@router.get('/live/status')
def live_status(request: Request):
    status = call(request, '/live/status')
    if request.query_params.get('target', 'jetson') == 'jetson':
        try:
            line_history.observe(request.app.state.store, status)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            status['history_issue'] = f'実験の観測値を保存できません。{exc}'
    return status


@router.post('/live/line')
def live_line(request: Request, body: dict):
    from .live_line import operation
    store = request.app.state.store
    result = operation(store, body, lambda payload: call(request, '/live/line', 'POST', payload))
    if result.get('revision'):
        try:
            line_history.remember(store, result)
            if not result.get('experiment'):
                result['history_issue'] = '履歴保存に対応した Jetson bridge に更新してください'
        except (OSError, ValueError, KeyError, TypeError) as exc:
            result['history_issue'] = f'Jetson の設定は取得済みですが、Notebook の履歴を保存できません。{exc}'
    return result


@router.post('/live/ftg-tuning')
def ftg_tuning(request: Request, body: dict):
    return call(request, '/live/ftg-tuning', 'POST', body)


@router.get('/live/parameters')
def parameters(request: Request, node: str = '', names: list[str] | None = Query(default=None, max_length=64)):
    body = {'operation': 'get', 'node': node}
    if names is not None:
        body['names'] = names
    return call(request, '/live/parameters', 'POST', body)


@router.post('/live/parameters')
def set_parameters(request: Request, body: dict):
    if not isinstance(body.get('node'), str) or not isinstance(body.get('values'), dict) or not body['values']:
        raise HTTPException(status_code=422, detail='node と values の指定が必要です')
    if 'preset' in body:
        target = request.query_params.get('target', 'jetson')
        if body['preset'] is not True or not isinstance(body.get('instance_id'), str) or not body['instance_id']:
            raise HTTPException(status_code=422, detail='プリセットの適用には現在の接続先の確認が必要です')
        validate_preset(body['node'], body['values'], target)
        # Older bridges interpret any request with "values" as a write. With a
        # separate key an old bridge can only read, including on custom nodes.
        result = call(request, '/live/parameters', 'POST', dict(operation='preset', node=body['node'],
                      target=target, instance_id=body['instance_id'], preset_values=body['values']))
        identity = result.get('identity', {})
        if (type(result.get('applied')) is not bool or not isinstance(result.get('values'), dict)
                or result.get('node') != body['node'] or result.get('requested') != body['values']
                or identity.get('environment') != target or identity.get('instance_id') != body['instance_id']
                or (result['applied'] and result['values'] != body['values'])):
            raise HTTPException(status_code=409, detail='プリセットの反映を確認できません。bridge の版と現在値を確認してください')
        return result
    return call(request, '/live/parameters', 'POST', {**body, 'operation': 'set'})


@router.get('/input/status')
def input_status(request: Request):
    return call(request, '/input/status')


@router.get('/input/profile')
def profile(request: Request):
    return call(request, '/input/profile')


@router.put('/input/profile')
def save_profile(request: Request, body: dict):
    return call(request, '/input/profile', 'PUT', body)


@router.post('/input/reload')
def reload_profile(request: Request):
    return call(request, '/input/reload', 'POST')


@router.post('/input/configure')
def configure(request: Request, body: dict):
    if type(body.get('enabled')) is not bool:
        raise HTTPException(status_code=422, detail='enabled は true / false で指定してください')
    return call(request, '/input/configure', 'POST', body)


@router.get('/teleop/status')
def teleop_status(request: Request):
    return call(request, '/teleop/status')


@router.get('/teleop/profile')
def teleop_profile(request: Request):
    return call(request, '/teleop/profile')


@router.put('/teleop/profile')
def save_teleop_profile(request: Request, body: dict):
    return call(request, '/teleop/profile', 'PUT', body)


@router.post('/teleop/reload')
def reload_teleop_profile(request: Request, body: dict):
    return call(request, '/teleop/reload', 'POST', body)


@router.post('/teleop/configure')
def configure_teleop(request: Request, body: dict):
    if type(body.get('enabled')) is not bool:
        raise HTTPException(status_code=422, detail='enabled は true / false で指定してください')
    return call(request, '/teleop/configure', 'POST', body)


@router.get('/propo/status')
def propo_status(request: Request):
    return call(request, '/propo/status')


@router.get('/propo/profile')
def propo_profile(request: Request):
    return call(request, '/propo/profile')


@router.put('/propo/profile')
def save_propo_profile(request: Request, body: dict):
    return call(request, '/propo/profile', 'PUT', body)


@router.post('/propo/calibration')
def change_pico_settings(request: Request, body: dict):
    return call(request, '/propo/calibration', 'POST', body)


@router.post('/propo/reload')
def reload_propo_profile(request: Request, body: dict):
    return call(request, '/propo/reload', 'POST', body)


@router.post('/propo/configure')
def configure_propo(request: Request, body: dict):
    if type(body.get('enabled')) is not bool:
        raise HTTPException(status_code=422, detail='enabled は true / false で指定してください')
    return call(request, '/propo/configure', 'POST', body)


@router.get('/vehicle/status')
def vehicle_status(request: Request):
    return call(request, '/vehicle/status')


@router.get('/vehicle/profile')
def vehicle_profile(request: Request):
    return call(request, '/vehicle/profile')


@router.put('/vehicle/profile')
def save_vehicle_profile(request: Request, body: dict):
    return call(request, '/vehicle/profile', 'PUT', body)


@router.get('/vehicle/rpm-calibration')
def rpm_calibration(request: Request):
    return call(request, '/vehicle/rpm-calibration')


@router.get('/vehicle/auto-calibration-input')
def auto_calibration_input(request: Request):
    return call(request, '/vehicle/auto-calibration-input')


@router.post('/vehicle/rpm-calibration')
def measure_rpm(request: Request, body: dict):
    return call(request, '/vehicle/rpm-calibration', 'POST', body)


@router.get('/recording/status')
def recording_status(request: Request):
    return call(request, '/recording/status')


@router.get('/esc/status')
def esc_status(request: Request):
    return call(request, '/esc/status')


@router.post('/esc/prepare')
def esc_prepare(request: Request, body: dict):
    return call(request, '/esc/prepare', 'POST', body)


@router.post('/esc/request-start')
def esc_request_start(request: Request, body: dict):
    return call(request, '/esc/request-start', 'POST', body)


@router.post('/esc/cancel')
def esc_cancel(request: Request, body: dict):
    return call(request, '/esc/cancel', 'POST', body)


@router.post('/esc/confirm-stopped')
def esc_confirm_stopped(request: Request, body: dict):
    return call(request, '/esc/confirm-stopped', 'POST', body)


@router.post('/esc/calibration-check')
def esc_calibration_check(request: Request, body: dict):
    return call(request, '/esc/calibration-check', 'POST', body)
