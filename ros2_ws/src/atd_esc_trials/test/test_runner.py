import os

import pytest

from atd_esc_trials.model import validate_steps
from atd_esc_trials.runner import confirm_trial, execute, run_reserved, TrialCancelled
from atd_esc_trials.stop import UiVisualStop
from atd_esc_trials.store import TrialStore


def step(action, level=None, seconds=.08):
    item = dict(action=action, duration_s=seconds)
    if level is not None:
        item['level'] = level
    return item


def plan():
    return [step('forward', .1), step('brake', .2), step('wait_stopped', seconds=.5),
            step('neutral'), step('reverse', .3), step('forward', .4)]


class Clock:
    now = 0.

    def sleep(self, seconds):
        self.now += seconds


class Board:
    esc_limits_us = (1101, 1850)

    def __init__(self):
        self.writes = []
        self.sequence = 0
        self.fault = False
        self.stuck_brake = False

    def command(self, throttle, enabled, *, reverse=False):
        self.writes.append((throttle, enabled, reverse))
        if enabled and self.fault:
            raise RuntimeError('操作権が変化')

    def feedback(self):
        self.sequence += 1
        throttle = self.writes[-1][0]
        pulse = 1500 - int(round(throttle * 1000) * (399 if throttle > 0 else 350) / 1000)
        return {'sequence': self.sequence, 'esc_us': 1600 if self.stuck_brake else pulse}


class Store:
    def __init__(self):
        self.events = []
        self.state = 'running'

    def status(self):
        return {'trial': {'id': 'a', 'status': self.state}}

    def update(self, key, **fields):
        self.events.append(fields)
        return self.status()


class Observer:
    def __init__(self, observe):
        self.observe = observe
        self.began = False

    def begin(self, _index):
        self.began = True

    def evidence(self):
        assert self.began
        return self.observe()


def drive(board, store, observe, steps=None):
    clock = Clock()
    execute(store, 'a', validate_steps(steps or plan()), board, Observer(observe),
            clock=lambda: clock.now, sleep=clock.sleep)


def test_forward_brake_stop_neutral_reverse_forward():
    board, store = Board(), Store()
    drive(board, store, lambda: '目視停止')
    changes = [record for i, record in enumerate(board.writes) if not i or record != board.writes[i - 1]]
    assert changes == [(0., True, False), (.1, True, False), (-.2, True, False),
                       (0., True, False), (-.3, True, True), (.4, True, False), (0., False, False)]
    states = [event['esc_state'] for event in store.events]
    assert [state for i, state in enumerate(states) if not i or states[i-1] != state] == [
        'forward', 'braking', 'wait_stopped', 'stopped_braking', 'neutral_after_stop', 'reverse', 'forward']
    assert any(event.get('stop_evidence') == '目視停止' for event in store.events)


def test_ui_mode_uses_the_browser_without_a_terminal_confirmation(tmp_path, monkeypatch):
    from atd_esc_trials import runner

    ui = TrialStore(tmp_path)
    trial = ui.prepare(plan())['trial']
    monkeypatch.setattr(runner.sys.stdin, 'isatty', lambda: False)
    monkeypatch.setattr(runner, 'confirm_trial', lambda *_: pytest.fail('UI mode must never read the terminal'))
    original_wait = runner.wait_for_ui_start

    def start_from_ui(store, key, permit):
        assert key == trial['id'] and ui.status()['trial']['status'] == 'queued'
        ui.request_ui_start(key, permit)
        return original_wait(store, key, permit)

    def simulate_execution(store, key, _port, stop, *, permit):
        assert isinstance(stop, UiVisualStop)
        store.claim(key, permit=permit, ui_visual_stop=True)
        stop.begin(2)
        assert stop.evidence() is None
        store.update(key, step_index=2, esc_state='wait_stopped', pwm_observed=True, feedback_sequence=1)
        ui.request_ui_stop_confirmation(key, 2)
        assert '目視確認' in stop.evidence()
        stop.begin(6)
        assert stop.evidence() is None
        return store.finish(key, 'succeeded')['trial']

    monkeypatch.setattr(runner, 'wait_for_ui_start', start_from_ui)
    monkeypatch.setattr(runner, 'run_reserved', simulate_execution)
    assert runner.main(['--port', '/dev/mock', '--root', str(tmp_path), '--start-source', 'ui']) == 0


@pytest.mark.parametrize('invalid', [
    [step('reverse', .1)], [step('brake', .1)], plan()[:2] + [step('neutral'), step('reverse', .1)],
    plan()[:3] + [step('reverse', .1)], [step('wait_stopped')], [step('forward', True)],
    [step('neutral', .1)], [step('forward', 1.1)], [step('forward', .00001)],
    [step('neutral', seconds=float('nan'))], [step('neutral', seconds=0)], []])
def test_reject_invalid_plan(invalid):
    with pytest.raises(ValueError):
        validate_steps(invalid)


@pytest.mark.parametrize('fault', ['timeout', 'takeover', 'cancel', 'no_neutral'])
def test_stop_failure_never_reverses(fault):
    board, store = Board(), Store()
    def observe():
        if fault == 'takeover':
            board.fault = True
        if fault == 'cancel':
            store.state = 'cancel_requested'
        if fault == 'no_neutral':
            board.stuck_brake = True
            return '目視停止'
        return None
    with pytest.raises(TrialCancelled if fault == 'cancel' else RuntimeError):
        drive(board, store, observe)
    assert not any(reverse for _, _, reverse in board.writes)
    assert board.writes[-1] == (0., False, False)
    assert board.writes.count((-.2, True, False)) > 2


def test_no_report_for_short_command_fails_before_next_step(tmp_path):
    class UnobservedBoard(Board):
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def feedback(self):
            return {'sequence': 1, 'esc_us': 1500}
    from contextlib import nullcontext
    board = UnobservedBoard()
    store = TrialStore(tmp_path)
    key = store.prepare([step('forward', .2, .02), step('brake', .1)])['trial']['id']
    trial = run_reserved(store, key, '', nullcontext(), board_factory=lambda _: board)
    assert trial['status'] == 'failed' and '1421' in trial['message']
    assert trial['step_index'] == 0 and trial['pwm_observed'] is None
    assert board.writes[-1] == (0., False, False)
    assert not any(throttle < 0 for throttle, *_ in board.writes)


def test_cancel_confirmation_without_typing_old_id(tmp_path):
    import threading
    store = TrialStore(tmp_path)
    key = store.prepare([step('neutral')])['trial']['id']
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd) as reader, os.fdopen(write_fd, 'w'):
        def replace():
            store.cancel(key)
            store.prepare([step('forward', .1)])
        timer = threading.Timer(.03, replace)
        timer.start()
        try:
            assert not confirm_trial(store, key, reader)
        finally:
            timer.join(1)


@pytest.mark.parametrize('scenario', ['success', 'timeout', 'lost', 'cancel', 'wrong_pwm'])
def test_calibration_requires_each_point_and_live_monitor(scenario):
    from atd_esc_trials.model import calibration_steps

    clock, board, store = Clock(), Board(), Store()
    store.monitor_at, store.confirmed = 0., None
    store.status = lambda: {'trial': dict(id='a', status=store.state, monitor_at=store.monitor_at,
                                          confirmed_point=store.confirmed)}
    seen = []

    def tick(seconds):
        clock.sleep(seconds)
        event = store.events[-1]
        index = event['step_index']
        if index == 1 and scenario == 'lost':
            return
        store.monitor_at = clock.now
        if index == 1 and scenario == 'cancel':
            store.state = 'cancel_requested'
        if index == 0 and scenario == 'wrong_pwm':
            board.stuck_brake = True
        if (index < 3 and store.confirmed != index and event['pwm_observed']
                and event['step_elapsed_s'] >= .2 and (index == 0 or scenario == 'success')):
            seen.append(event['pwm_us'])
            store.confirmed = index

    def run():
        execute(store, 'a', calibration_steps(), board, None, clock=lambda: clock.now, sleep=tick)
    if scenario == 'success':
        run()
        assert seen == [1500, 1101, 1850]
        assert store.events[-1]['esc_limits_us'] == [1101, 1850]
        assert store.events[-1]['pwm_us'] == 1500 and store.events[-1]['pwm_observed']
    else:
        message = {'timeout': '確認期限', 'lost': '監視', 'cancel': '中止', 'wrong_pwm': '変化'}[scenario]
        with pytest.raises(RuntimeError, match=message):
            run()
        assert not any(t < 0 for t, *_ in board.writes)
        if scenario == 'lost':
            assert clock.now < 3.
    assert not any(reverse for _, _, reverse in board.writes)
    assert board.writes[-1] == (0., False, False)


def test_calibration_cannot_run_as_an_ordinary_timed_plan():
    from atd_esc_trials.model import calibration_steps, trial_steps

    steps = calibration_steps()
    with pytest.raises(ValueError):
        validate_steps(steps)
    steps[1]['duration_s'] = 300
    with pytest.raises(ValueError):
        trial_steps(dict(steps=steps, calibration='tble-04sr'))
