"""予約をローカル端末で承認し、Pico の操作権を持つ間だけ手順を実行する。"""
import argparse
import select
import signal
import sys
import termios
import time

from .board import Board
from .model import CALIBRATION_LINK_S, EscState, calibration_pwm, trial_steps
from .stop import LocalizationStop, UiVisualStop, VisualStop
from .store import TrialStore


class TrialCancelled(RuntimeError):
    pass


def _check_owner(reply, key):
    trial = reply['trial']
    if not trial or trial['id'] != key or trial['status'] != 'running':
        raise TrialCancelled('試験が中止されました')


def execute(store, key, steps, board, stop, *, clock=time.monotonic, sleep=time.sleep):
    """board は排他取得済み。各送信時にも Board が操作権・異常・時刻・経路を検査する。"""
    machine = EscState()
    _check_owner(store.status(), key)
    try:
        _, forward, brake, _ = calibration_pwm(board.esc_limits_us)
        board.command(0.0, True)  # HOST 経路かつ実際の基板報告が中立になるまで待つ
        for index, step in enumerate(steps):
            _check_owner(store.status(), key)
            machine.apply(step)
            action = step['action']
            checkpoint = step.get('checkpoint', False)
            confirmed = False
            if action == 'wait_stopped':
                stop.begin(index)
            sample = board.feedback()
            start_sequence = sample['sequence']
            milli = round(machine.throttle * 1000)
            span = 1500 - forward if milli >= 0 else brake - 1500
            target_pwm = 1500 - int(milli * span / 1000)  # firmware と同じ 0 方向への丸め
            if milli and target_pwm == 1500:
                raise ValueError('設定端点では指令が ESC 中立に丸められます')
            start = clock()
            deadline = start + step['duration_s']
            next_log = next_cancel_check = start
            last_logged = None
            observed = False
            while True:
                now = clock()
                if now >= next_cancel_check:
                    status = store.status()
                    _check_owner(status, key)
                    now = clock()
                    if checkpoint:
                        trial = status['trial']
                        if not 0 <= now - trial['monitor_at'] < CALIBRATION_LINK_S:
                            raise RuntimeError('校正画面の監視が途絶えました')
                        confirmed = trial.get('confirmed_point') == index
                    next_cancel_check = now + 0.05
                if now < deadline:
                    board.command(machine.throttle, True, reverse=machine.state == 'reverse')
                sample = board.feedback()
                now = clock()
                # S は C の ACK ではない。手順開始後に届いた HOST 経路の実出力値を照合する。
                matched = sample['sequence'] != start_sequence and sample['esc_us'] == target_pwm
                expired = now >= deadline
                if now > deadline and not observed:
                    matched = False
                evidence = stop.evidence() if action == 'wait_stopped' and matched and not expired else None
                if evidence and clock() >= deadline:
                    evidence, expired = None, True
                changed = (sample['esc_us'], matched) != last_logged
                if changed or expired or evidence or now >= next_log:
                    _check_owner(store.update(key, step_index=index, esc_state=machine.state,
                                             throttle=machine.throttle, pwm_us=sample['esc_us'],
                                             esc_limits_us=[forward, brake],
                                             requested_pwm_us=target_pwm, pwm_observed=matched,
                                             feedback_sequence=sample['sequence'], step_elapsed_s=now - start,
                                             message=f'手順 {index + 1}/{len(steps)}　{action}'), key)
                    next_log = now + 0.2
                    last_logged = (sample['esc_us'], matched)
                if observed and not matched:
                    raise RuntimeError(f'手順 {index + 1} で基板の ESC 出力が指令から変化しました')
                observed = matched
                if checkpoint and confirmed and matched and not expired:
                    break
                if checkpoint and not observed and now - start >= .5:
                    raise RuntimeError('校正 PWM の一致を確認できません')
                if evidence:
                    machine.confirm_stopped()
                    _check_owner(store.update(key, esc_state=machine.state, stop_evidence=evidence,
                                              message=evidence), key)
                    break
                if expired:
                    if not observed:
                        raise RuntimeError(f'手順 {index + 1} の {target_pwm} µs を期限内に基板状態で確認できません')
                    if checkpoint:
                        raise RuntimeError('校正の確認期限に達しました。最初からやり直してください')
                    if action == 'wait_stopped':
                        raise RuntimeError('停止確認が期限に達しました')
                    break
                sleep(min(0.02, max(0., deadline - clock())))
    finally:
        board.command(0.0, False)


def run_reserved(store, key, port, stop, *, board_factory=Board, permit=None):
    trial = store.claim(key, permit=permit, ui_visual_stop=isinstance(stop, UiVisualStop))['trial']
    try:
        steps = trial_steps(trial)
        with stop:
            with board_factory(port) as board:
                execute(store, key, steps, board, stop)
    except (KeyboardInterrupt, TrialCancelled):
        status, message = 'cancelled', '試験を中止し、HOST 出力の解除処理を行いました'
    except Exception as exc:
        status, message = 'failed', f'試験を終了しました。{exc}'
    else:
        status, message = 'succeeded', '手順完了。中立の解除指令を送信しました'
        if trial.get('calibration'):
            message = '中立復帰と HOST 解除を確認しました。ESC の登録結果は本体で確認してください'
    # 操作権を返した後の PWM・走行状態はこのセッションでは観測できない。
    return store.finish(key, status, esc_state='unknown', throttle=None, pwm_us=None,
                        requested_pwm_us=None, pwm_observed=None, message=message)['trial']


def confirm_trial(store, key, stream):
    print('開始する試験 ID を入力してください > ', end='', flush=True)
    while True:
        trial = store.status()['trial']
        if not trial or trial['id'] != key or trial['status'] != 'queued':
            return False
        if select.select([stream], [], [], 0.2)[0]:
            return stream.readline().strip() == key


def wait_for_ui_start(store, key, permit):
    while True:
        trial = store.status()['trial']
        armed = trial.get('ui_start') if trial and trial['id'] == key and trial['status'] == 'queued' else None
        if not armed or armed['permit'] != permit:
            return False
        if armed['requested']:
            return True
        time.sleep(.1)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Jetson 端末で予約済みの ESC 試験を確認・実行します')
    parser.add_argument('--port', required=True, help='Pico Rev6 CDC0 (if00) のデバイスパス')
    parser.add_argument('--root', help='Jetson の試験保存先')
    parser.add_argument('--stop-source', choices=('visual', 'localization'), default='visual',
                        help='停止確認の方法。既定は車両を目視して STOP を入力')
    parser.add_argument('--start-source', choices=('terminal', 'ui'), default='terminal',
                        help='ui はブラウザで開始し、目視の停止確認もブラウザで操作')
    args = parser.parse_args(argv)
    ui_start = args.start_source == 'ui'
    if not ui_start and not sys.stdin.isatty():
        parser.exit(2, '開始確認には Jetson の対話端末が必要です\n')
    store = TrialStore(args.root)
    try:
        trial = store.status()['trial']
        if not trial or trial['status'] != 'queued':
            raise ValueError('予約された試験がありません')
        steps = trial_steps(trial)
        if trial.get('calibration') and not ui_start:
            raise ValueError('ESC 校正は start_source:=ui で起動してください')
        print(f"ESC 試験 {trial['id']}  ポート {args.port}  停止確認 {args.stop_source}")
        for index, step in enumerate(steps, 1):
            level = f" {step['level']:.3g}" if 'level' in step else ''
            seconds = '確認期限' if step.get('checkpoint') or step['action'] == 'wait_stopped' else '保持'
            print(f"  {index:2d}. {step['action']}{level}　{seconds} {step['duration_s']:g} 秒")
        print('車両の静止、ESC の中立、プロポの HOST 許可を確認してください。Ctrl+C で中止できます。')
        if not ui_start:
            termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
            if not confirm_trial(store, trial['id'], sys.stdin):
                print('試験は開始していません')
                return 1
        if args.stop_source == 'localization' and not trial.get('calibration'):
            stop = LocalizationStop()
        else:
            stop = UiVisualStop(store, trial['id']) if ui_start else VisualStop()
        previous = signal.getsignal(signal.SIGTERM)
        def terminate(*_):
            raise TrialCancelled('試験を中止しました')
        signal.signal(signal.SIGTERM, terminate)
        try:
            if ui_start:
                with store.arm_ui_start(trial['id']) as permit:
                    print('Notebook の ESC 試験画面で「試験を開始」を押してください。Ctrl+C で取り消せます。', flush=True)
                    if not wait_for_ui_start(store, trial['id'], permit):
                        print('試験は開始していません')
                        return 1
                    result = run_reserved(store, trial['id'], args.port, stop, permit=permit)
            else:
                result = run_reserved(store, trial['id'], args.port, stop)
        finally:
            signal.signal(signal.SIGTERM, previous)
        print(result['message'])
        return 0 if result['status'] == 'succeeded' else 1
    except (KeyboardInterrupt, EOFError, OSError, ValueError, RuntimeError) as exc:
        print(f'試験を終了しました。{exc}', file=sys.stderr)
        return 1
