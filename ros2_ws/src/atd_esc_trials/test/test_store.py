from concurrent.futures import ThreadPoolExecutor
import json
import os
import subprocess
import sys

import pytest

from atd_esc_trials.store import TrialStore


PLAN = [{'action': 'forward', 'level': .1, 'duration_s': .2}]


def test_trial_timestamp_jst_and_legacy_pointer(tmp_path, monkeypatch):
    monkeypatch.setattr('time.time', lambda: 0.)
    trial = TrialStore(tmp_path).prepare(PLAN)['trial']
    assert trial['id'].startswith('1970-01-01_09-00-00_')
    assert (tmp_path / (trial['id'] + '.jsonl')).is_file()
    assert TrialStore(tmp_path).status()['trial']['id'] == trial['id']
    trial['id'] = 'a' * 32
    (tmp_path / 'latest.json').write_text(json.dumps(trial['id']))
    (tmp_path / (trial['id'] + '.json')).write_text(json.dumps(trial))
    assert TrialStore(tmp_path).status()['trial']['id'] == trial['id']


def test_cannot_start_cancelled_or_replaced_plan(tmp_path):
    store = TrialStore(tmp_path)
    def prepare(_):
        try:
            return TrialStore(tmp_path).prepare(PLAN)['trial']['id']
        except ValueError:
            return None
    with ThreadPoolExecutor(2) as pool:
        ids = [key for key in pool.map(prepare, (0, 1)) if key]
    assert len(ids) == 1
    first = ids[0]
    assert store.cancel(first)['trial']['status'] == 'cancelled'
    with pytest.raises(ValueError):
        store.claim(first)
    second = store.prepare(PLAN)['trial']['id']
    with pytest.raises(ValueError):
        store.cancel(first)
    assert store.status()['trial']['id'] == second
    assert json.loads((tmp_path/(first+'.json')).read_text())['status'] == 'cancelled'


def test_owner_and_cancel_during_final_step(tmp_path, monkeypatch):
    runner, ui = TrialStore(tmp_path), TrialStore(tmp_path)
    key = ui.prepare(PLAN)['trial']['id']
    runner.claim(key)
    assert ui.status()['trial']['status'] == 'running'
    with pytest.raises(ValueError):
        ui.update(key, pwm_us=1500)
    with pytest.raises(ValueError):
        runner.update(key, steps=[])
    runner.update(key, step_index=0, pwm_us=1450, throttle=.1, feedback_sequence=10)
    active = ui.status()['trial']
    assert active['feedback_stale'] is False
    with monkeypatch.context() as patch:
        patch.setattr('atd_esc_trials.store.time.time', lambda: active['feedback_at'] + 3)
        assert ui.status()['trial']['feedback_stale'] is True
    assert ui.cancel(key)['trial']['status'] == 'cancel_requested'
    assert runner.update(key, throttle=0)['trial']['status'] == 'cancel_requested'
    assert runner.finish(key, 'succeeded')['trial']['status'] == 'cancelled'
    history = ui.status()['trial']['state_history']
    assert history[-1]['status'] == 'cancelled' and any(row['pwm_us'] == 1450 for row in history)
    events = [json.loads(line) for line in (tmp_path/(key+'.jsonl')).read_text().splitlines()]
    assert any(event.get('pwm_us') == 1450 for event in events)
    assert events[-1]['status'] == 'cancelled'


def test_abrupt_process_exit_never_resumes_previous_trial(tmp_path):
    import atd_esc_trials.store as module
    from pathlib import Path
    store = TrialStore(tmp_path)
    key = store.prepare(PLAN)['trial']['id']
    env = dict(os.environ, PYTHONPATH=str(Path(module.__file__).resolve().parents[1]))
    subprocess.run([sys.executable, '-c', 'import os,sys; from atd_esc_trials.store import TrialStore; '
        'r=TrialStore(sys.argv[1]); r.claim(sys.argv[2]); os._exit(0)', str(tmp_path), key], check=True, env=env)
    assert store.status()['trial']['status'] == 'failed'
    assert store.status()['trial']['esc_state'] == 'unknown'
    assert store.prepare(PLAN)['trial']['id'] != key


def test_ui_start_cancellation_and_runner_ownership(tmp_path):
    runner, ui = TrialStore(tmp_path), TrialStore(tmp_path)
    key = ui.prepare(PLAN)['trial']['id']
    with runner.arm_ui_start(key) as permit:
        with pytest.raises(ValueError):
            runner.claim(key, permit=permit)
        assert ui.request_ui_start(key, permit)['trial']['status'] == 'queued'
        with pytest.raises(ValueError):
            ui.claim(key, permit=permit)
        ui.cancel(key)
        with pytest.raises(ValueError):
            runner.claim(key, permit=permit)
    next_key = ui.prepare(PLAN)['trial']['id']
    with runner.arm_ui_start(next_key) as next_permit:
        assert next_permit != permit
        with pytest.raises(ValueError):
            ui.request_ui_start(next_key, permit)
    assert 'ui_start' not in ui.status()['trial']
    assert runner.claim(next_key)['trial']['status'] == 'running'
    runner.finish(next_key, 'succeeded')


def test_abrupt_exit_revokes_ui_start_even_with_an_accepted_request(tmp_path):
    from pathlib import Path
    import atd_esc_trials.store as module

    ui = TrialStore(tmp_path)
    key = ui.prepare(PLAN)['trial']['id']
    env = dict(os.environ, PYTHONPATH=str(Path(module.__file__).resolve().parents[1]))
    permit = subprocess.check_output(
        [sys.executable, '-c', 'import os,sys; from atd_esc_trials.store import TrialStore\n'
         'r=TrialStore(sys.argv[1]); key=sys.argv[2]\n'
         'with r.arm_ui_start(key) as permit:\n'
         '    r.request_ui_start(key, permit); print(permit, flush=True); os._exit(0)\n',
         str(tmp_path), key], env=env, text=True).strip()
    trial = ui.status()['trial']
    assert trial['status'] == 'queued' and 'ui_start' not in trial
    with pytest.raises(ValueError):
        ui.request_ui_start(key, permit)
