"""Notebook → Jetson bridge dispatch → queued plan. No serial port is opened."""
import importlib.util
from pathlib import Path
import threading
from types import SimpleNamespace

from fastapi import FastAPI
from fastapi.testclient import TestClient
import pytest

from atd_api import live_input
from atd_api.jetson_bridge import BridgeUnavailable, REMOTE


@pytest.fixture
def session(tmp_path, monkeypatch):
    pytest.importorskip('yaml', reason='Jetson bridge の依存がある環境で結合検証する')
    src = Path(__file__).resolve().parents[4] / 'ros2_ws/src'
    for package in ('atd_control', 'atd_esc_trials', 'atd_joy', 'atd_localization', 'atd_teleop',
                    'atd_rc_input', 'atd_vehicle_description', 'atd_web_bridge'):
        monkeypatch.syspath_prepend(str(src / package))
    from atd_esc_trials.store import TrialStore
    path = src / 'atd_web_bridge/test/test_teleop_routes.py'
    spec = importlib.util.spec_from_file_location('stub_ros', path)
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    kind = helper.load_bridge_module().BridgeNode
    node = object.__new__(kind)
    node.settings = {'esc_trials_enabled': True}
    node.identity = {'instance_id': 'this-jetson'}
    node.operation_lock = threading.RLock()
    node.esc_trials = TrialStore(tmp_path)
    app = FastAPI()
    app.state.store = SimpleNamespace(connection=lambda: {})
    app.include_router(live_input.router, prefix='/api')
    def request(_connection, path, method, body):
        try:
            return dict(**node.dispatch(path, method, body or {}), connected=True, identity=node.identity)
        except ValueError as exc:
            raise BridgeUnavailable(str(exc)) from exc
    monkeypatch.setattr(live_input, 'bridge_request', request)
    return TestClient(app), node


def test_remote_edits_only_queue_local_plan(session):
    client, node = session
    payload = {'steps': [{'action': 'forward', 'duration_s': .4, 'level': .1}], 'instance_id': 'this-jetson'}
    assert client.get('/api/esc/status').json()['trial'] is None
    node.settings['esc_trials_enabled'] = False
    assert not client.post('/api/esc/prepare', json=payload).is_success
    node.settings['esc_trials_enabled'] = True
    assert not client.post('/api/esc/prepare', json=dict(payload, instance_id='former')).is_success
    assert not client.post('/api/esc/prepare', json=dict(payload, steps=[dict(payload['steps'][0],action='reverse')])).is_success
    trial = client.post('/api/esc/prepare', json=payload).json()['trial']
    assert trial['status'] == 'queued' and trial['pwm_us'] is None
    assert not client.post('/api/esc/prepare', json=payload).is_success
    for route in ('start','claim','command','confirm','throttle'):
        assert client.post('/api/esc/' + route, json={'id': trial['id']}).status_code == 404
        with pytest.raises(ValueError, match='Unsupported'):
            node.dispatch('/esc/' + route, 'POST', {})
    assert client.post('/api/esc/cancel', json={'id':trial['id']}).json()['trial']['status'] == 'cancelled'
    assert client.get('/api/esc/status').json()['trial']['state_history'][-1]['status'] == 'cancelled'


def test_ui_start_requires_local_permission_for_the_same_trial_and_bridge(session):
    client, node = session
    payload = {'steps': [{'action': 'forward', 'duration_s': .4, 'level': .1}], 'instance_id': 'this-jetson'}
    key = client.post('/api/esc/prepare', json=payload).json()['trial']['id']
    path = '/esc/request-start'
    assert repr(path) in REMOTE
    body = dict(id=key, instance_id='this-jetson', permit='unknown')
    assert not client.post('/api' + path, json=body).is_success
    local = type(node.esc_trials)(node.esc_trials.root)
    with local.arm_ui_start(key) as permit:
        approved = client.get('/api/esc/status').json()['trial']
        assert approved['ui_start']['permit'] == permit and not approved['ui_start']['requested']
        assert not client.post('/api' + path, json=body).is_success
        body['permit'] = permit
        assert not client.post('/api' + path, json=dict(body, instance_id='old-jetson')).is_success
        assert not client.post('/api' + path, json=dict(body, steps=[])).is_success
        node.settings['esc_trials_enabled'] = False
        assert not client.post('/api' + path, json=body).is_success
        node.settings['esc_trials_enabled'] = True
        reply = client.post('/api' + path, json=body)
        assert reply.json()['trial']['status'] == 'queued'
        assert reply.json()['trial']['ui_start']['requested']
        assert local.claim(key, permit=permit)['trial']['status'] == 'running'
        assert not client.post('/api' + path, json=body).is_success
        local.finish(key, 'succeeded')


def test_ui_stop_confirmation_is_bound_to_the_running_step(session, monkeypatch):
    client, node = session
    plan = [{'action': 'forward', 'duration_s': 1., 'level': .1},
            {'action': 'brake', 'duration_s': .2, 'level': .1},
            {'action': 'wait_stopped', 'duration_s': 5.}]
    key = node.esc_trials.prepare(plan)['trial']['id']
    path = '/esc/confirm-stopped'
    body = dict(id=key, instance_id='this-jetson', step_index=2)
    assert repr(path) in REMOTE
    assert not client.post('/api' + path, json=body).is_success
    local = type(node.esc_trials)(node.esc_trials.root)
    with local.arm_ui_start(key) as permit:
        node.esc_trials.request_ui_start(key, permit)
        local.claim(key, permit=permit, ui_visual_stop=True)
        local.update(key, step_index=2, esc_state='wait_stopped', pwm_observed=False, feedback_sequence=1)
        assert not client.post('/api' + path, json=body).is_success
        latest = local.update(key, pwm_observed=True, feedback_sequence=2)['trial']
        assert not client.post('/api' + path, json=dict(body, step_index=1)).is_success
        with monkeypatch.context() as patch:
            patch.setattr('atd_esc_trials.store.time.time', lambda: latest['feedback_at'] + 2)
            assert not client.post('/api' + path, json=body).is_success
        assert not client.post('/api' + path, json=dict(body, instance_id='old-jetson')).is_success
        answer = client.post('/api' + path, json=body)
        assert answer.json()['trial']['ui_stopped_step'] == 2
        local.update(key, esc_state='stopped_braking')
        assert not client.post('/api' + path, json=body).is_success
        local.finish(key, 'succeeded')


def test_calibration_is_fixed_and_bound_to_current_point(session, monkeypatch):
    client, node = session
    payload = dict(instance_id='this-jetson', calibration='tble-04sr')
    prepare = '/api/esc/prepare'
    assert not client.post(prepare, json=dict(payload, steps=[])).is_success
    assert not client.post(prepare, json=dict(payload, calibration='other')).is_success
    trial = client.post(prepare, json=payload).json()['trial']
    assert trial['calibration'] == 'tble-04sr'
    assert [s['action'] for s in trial['steps']] == ['neutral', 'forward', 'brake', 'neutral']
    local = type(node.esc_trials)(node.esc_trials.root)
    key = trial['id']
    with pytest.raises(ValueError):
        local.claim(key)
    with local.arm_ui_start(key) as permit:
        start = dict(instance_id='this-jetson', id=key, permit=permit)
        assert not client.post('/api/esc/request-start', json=start).is_success
        assert client.post('/api/esc/request-start', json=dict(start, isolated=True)).is_success
        local.claim(key, permit=permit)
        path = '/api/esc/calibration-check'
        assert repr('/esc/calibration-check') in REMOTE
        body = dict(start, step_index=None)
        assert client.post(path, json=body).is_success
        local.update(key, step_index=0, pwm_us=1500, requested_pwm_us=1500, esc_limits_us=[1101, 1850],
                     pwm_observed=False, feedback_sequence=1)
        body['step_index'] = 0
        assert not client.post(path, json=body).is_success
        current = local.update(key, pwm_observed=True, feedback_sequence=2)['trial']
        for invalid in [dict(permit='old'), dict(step_index=True), dict(step_index=1), dict(id='other'),
                        dict(instance_id='other'), dict(throttle=1.)]:
            assert not client.post(path, json={**body, **invalid}).is_success
        with monkeypatch.context() as patch:
            patch.setattr('atd_esc_trials.store.time.time', lambda: current['feedback_at'] + 1)
            assert not client.post(path, json=body).is_success
        assert client.post(path, json=body).json()['trial']['confirmed_point'] == 0
        local.update(key, step_index=1, pwm_us=1000, requested_pwm_us=1000, feedback_sequence=3)
        assert not client.post(path, json=body).is_success
        assert not client.post(path, json=dict(body, step_index=1)).is_success
        local.update(key, pwm_us=1101, requested_pwm_us=1101, feedback_sequence=4)
        assert client.post(path, json=dict(body, step_index=1)).is_success
        local.cancel(key)
        assert not client.post(path, json=dict(body, step_index=1)).is_success
        local.finish(key, 'cancelled')
