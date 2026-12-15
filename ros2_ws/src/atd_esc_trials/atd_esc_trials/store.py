"""Jetson-local immutable trial plans, exclusive execution and observation log."""
import contextlib
from datetime import datetime, timedelta, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import time
import uuid

from .model import CALIBRATION_LINK_S, calibration_pwm, calibration_steps, validate_steps

class TrialStore:
    def __init__(self, root=None):
        self.root = Path(root or '/data/results/runs/esc_trials')
        self.lease = None
        self.claimed_id = None
        self.armed_id = None

    @contextlib.contextmanager
    def _lock(self):
        self.root.mkdir(parents=True, exist_ok=True)
        with (self.root / '.store.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def _save(self, path, value):
        with tempfile.NamedTemporaryFile('w', dir=self.root, delete=False) as out:
            name = out.name
            try:
                json.dump(value, out, ensure_ascii=False, allow_nan=False)
                out.flush()
                os.replace(name, path)
            finally:
                Path(name).unlink(missing_ok=True)

    def _record(self, trial):
        trial['updated_at'] = time.time()
        history = trial.setdefault('state_history', [])
        observed = ('status', 'step_index', 'esc_state', 'throttle', 'pwm_us', 'requested_pwm_us', 'pwm_observed')
        if not history or any(history[-1].get(k) != trial.get(k) for k in observed):
            history.append({k: trial.get(k) for k in (*observed, 'updated_at', 'message')})
            del history[:-1024]
        self._save(self.root / (trial['id'] + '.json'), trial)
        with (self.root / (trial['id'] + '.jsonl')).open('a') as log:
            event = {k: v for k, v in trial.items() if k not in ('steps', 'created_at', 'state_history', 'ui_start')}
            log.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')

    def _lease(self):
        file = (self.root / '.runner.lock').open('a')
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            file.close()
            return None
        return file

    def _current(self):
        pointer = self.root / 'latest.json'
        if not pointer.exists():
            return None
        key = json.loads(pointer.read_text())
        if not isinstance(key, str) or not re.fullmatch(r'(?:[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}_)?[0-9a-f]{32}', key):
            raise ValueError('試験 ID が不正です')
        trial = json.loads((self.root / (key + '.json')).read_text())
        if trial['status'] == 'queued' and trial.get('ui_start') and self.armed_id != key:
            lease = self._lease()
            if lease:
                with lease:
                    trial.pop('ui_start')
                    trial['message'] = 'Jetson の試験セッションが終了しました。予約を取り消してから再予約してください'
                    self._record(trial)
        if trial['status'] in ('running', 'cancel_requested') and self.claimed_id != key:
            lease = self._lease()
            if lease:
                with lease:
                    trial.update(status='failed', esc_state='unknown', throttle=None, pwm_us=None,
                                 requested_pwm_us=None, pwm_observed=None,
                                 message='Jetson 実行プロセスが終了しました。現在の出力は不明です')
                    self._record(trial)
        return trial

    @staticmethod
    def _feedback_fresh(trial):
        reported = trial.get('feedback_at')
        return reported is not None and 0 <= time.time() - reported <= .75

    def status(self):
        with self._lock():
            trial = self._current()
            if trial and trial['status'] in ('running', 'cancel_requested'):
                # The bridge may still answer while the terminal process is suspended.
                trial['feedback_stale'] = not self._feedback_fresh(trial)
            return {'trial': trial}

    def prepare(self, steps):
        return self._prepare(validate_steps(steps))

    def prepare_calibration(self):
        return self._prepare(calibration_steps(), calibration='tble-04sr')

    def _prepare(self, normalized, **metadata):
        with self._lock():
            current = self._current()
            if current and current['status'] in ('queued', 'running', 'cancel_requested'):
                raise ValueError('予約中または実行中の試験があります')
            started = time.time()
            stamp = datetime.fromtimestamp(started, timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
            trial = dict(id=stamp + '_' + uuid.uuid4().hex, created_at=started, status='queued',
                         steps=normalized, step_index=None, esc_state='unknown', throttle=None,
                         pwm_us=None, message='Jetson の試験セッションで手順を確認しています', **metadata)
            self._record(trial)
            self._save(self.root / 'latest.json', trial['id'])
            return {'trial': trial}

    def _require(self, key):
        current = self._current()
        if not current or current['id'] != key:
            raise ValueError('対象の試験が変わりました。画面を更新してください')
        return current

    @contextlib.contextmanager
    def arm_ui_start(self, key):
        """Bind UI start to a reserved trial and a live Jetson runner."""
        with self._lock():
            trial = self._require(key)
            if trial['status'] != 'queued' or self.lease is not None:
                raise ValueError('この試験には開始許可を出せません')
            lease = self._lease()
            if lease is None:
                raise ValueError('別の実行プロセスが起動中です')
            permit = uuid.uuid4().hex
            try:
                trial.update(ui_start=dict(permit=permit, requested=False),
                             message='Notebook の「試験を開始」を待っています')
                self._record(trial)
            except BaseException:
                lease.close()
                raise
            self.lease, self.armed_id = lease, key
        try:
            yield permit
        finally:
            with self._lock():
                if self.armed_id == key:
                    try:
                        trial = self._current()
                        if trial and trial['id'] == key and trial.pop('ui_start', None):
                            trial['message'] = 'Jetson の試験セッションが終了しました。予約を取り消してから再予約してください'
                            self._record(trial)
                    finally:
                        self.lease.close()
                        self.lease, self.armed_id = None, None

    def request_ui_start(self, key, permit, *, isolated=False):
        with self._lock():
            trial = self._require(key)
            armed = trial.get('ui_start')
            if trial['status'] != 'queued' or not armed or permit != armed['permit']:
                raise ValueError('Jetson の有効な試験セッションを確認できません')
            if trial.get('calibration') and armed['requested']:
                raise ValueError('校正開始はすでに受け付けています')
            if trial.get('calibration') and isolated is not True:
                raise ValueError('校正にはモーターから駆動系を切り離したことの確認が必要です')
            if not armed['requested']:
                armed['requested'] = True
                trial['message'] = 'Jetson が開始要求を受け付けました'
                self._record(trial)
            return {'trial': trial}

    def calibration_check(self, key, permit, step_index=None):
        """開始した画面だけから監視継続・現在の LED 確認を受ける。出力値は受け取らない。"""
        with self._lock():
            trial = self._require(key)
            now = time.monotonic()
            if (trial['status'] != 'running' or trial.get('calibration') != 'tble-04sr'
                    or not isinstance(permit, str)
                    or hashlib.sha256(permit.encode()).hexdigest() != trial.get('calibration_owner')
                    or not 0 <= now - trial['monitor_at'] < CALIBRATION_LINK_S):
                raise ValueError('校正を開始した画面と有効なセッションを確認してください')
            if step_index is not None:
                targets = calibration_pwm(trial.get('esc_limits_us'))
                if (type(step_index) is not int or not 0 <= step_index < 3
                        or trial.get('step_index') != step_index or not self._feedback_fresh(trial)
                        or trial.get('pwm_observed') is not True
                        or trial.get('pwm_us') != targets[step_index]
                        or trial.get('requested_pwm_us') != targets[step_index]):
                    raise ValueError('現在の校正段階と新しい PWM 一致報告が必要です')
                trial['confirmed_point'] = step_index
            trial['monitor_at'] = now
            if step_index is None:
                self._save(self.root / (key + '.json'), trial)
            else:
                self._record(trial)
            trial['feedback_stale'] = not self._feedback_fresh(trial)
            return {'trial': trial, 'enabled': True}

    def request_ui_stop_confirmation(self, key, step_index):
        with self._lock():
            trial = self._require(key)
            if (trial['status'] != 'running' or not trial.get('ui_visual_stop')
                    or type(step_index) is not int or step_index != trial.get('step_index')
                    or trial['esc_state'] != 'wait_stopped' or trial.get('pwm_observed') is not True
                    or not self._feedback_fresh(trial)):
                raise ValueError('現在の停止確認ステップと新しい基板出力の報告を確認してください')
            if trial.get('ui_stopped_step') != step_index:
                trial['ui_stopped_step'] = step_index
                self._record(trial)
            return {'trial': trial}

    def claim(self, key, *, permit=None, ui_visual_stop=False):
        with self._lock():
            trial = self._require(key)
            if trial['status'] != 'queued':
                raise ValueError('この試験は開始できません')
            if permit is None:
                if trial.get('calibration'):
                    raise ValueError('ESC 校正は start_source:=ui で開始してください')
                if self.lease is not None or trial.get('ui_start'):
                    raise ValueError('この試験は開始できません')
                lease = self._lease()
                if lease is None:
                    raise ValueError('別の実行プロセスが起動中です')
            else:
                armed = trial.get('ui_start')
                if self.armed_id != key or not armed or permit != armed['permit'] or not armed['requested']:
                    raise ValueError('有効な UI 開始要求がありません')
                lease = self.lease
            try:
                trial.pop('ui_start', None)
                if trial.get('calibration'):
                    trial.update(calibration_owner=hashlib.sha256(permit.encode()).hexdigest(),
                                 monitor_at=time.monotonic())
                trial.update(status='running', ui_visual_stop=ui_visual_stop, message='Jetson で試験を開始しました')
                self._record(trial)
            except BaseException:
                if permit is None:
                    lease.close()
                raise
            self.lease, self.claimed_id, self.armed_id = lease, key, None
            return {'trial': trial}

    def cancel(self, key):
        with self._lock():
            trial = self._require(key)
            if trial['status'] == 'queued':
                trial.pop('ui_start', None)
                trial.update(status='cancelled', message='開始前に予約を取り消しました')
            elif trial['status'] == 'running':
                trial.update(status='cancel_requested', message='Jetson に中止を要求しました')
            else:
                return {'trial': trial}
            self._record(trial)
            return {'trial': trial}

    def _owned(self, key, fields):
        if self.claimed_id != key or self.lease is None:
            raise ValueError('この端末は試験の実行者ではありません')
        if {'id', 'status', 'steps', 'created_at', 'updated_at', 'state_history',
                'ui_start', 'ui_visual_stop', 'ui_stopped_step', 'calibration',
                'calibration_owner', 'monitor_at', 'confirmed_point'} & fields.keys():
            raise ValueError('試験の識別情報・手順は変更できません')
        return self._require(key)

    def update(self, key, **fields):
        with self._lock():
            trial = self._owned(key, fields)
            trial.update(fields)
            if 'feedback_sequence' in fields:
                trial['feedback_at'] = time.time()
            self._record(trial)
            return {'trial': trial}

    def finish(self, key, status, **fields):
        if status not in ('succeeded', 'failed', 'cancelled'):
            raise ValueError('不正な試験終了状態です')
        with self._lock():
            trial = self._owned(key, fields)
            if status == 'succeeded' and trial['status'] == 'cancel_requested':
                status = 'cancelled'
                fields['message'] = '試験終了時に中止を受け付けました'
            try:
                trial.update(status=status, **fields)
                self._record(trial)
            finally:
                self.lease.close()
                self.lease = self.claimed_id = None
            return {'trial': trial}
