import { useEffect, useState } from 'react';
import { driveReadout, monitorResponseDeadline, PREVIOUS_BOARD_MS } from './drive_monitor';
import type { ManualDriveBoard, ManualDriveObservation } from './drive_monitor';
import './drive_monitor.css';

function axisText(value: number | null) {
  return value === null ? '—' : (value > 0 ? '+' : '') + value.toFixed(2);
}

export function ManualDrivePanel({connected, observation, requestedAt, receivedAt, bridgeId, connectionIssue}: {
  connected: boolean; observation?: ManualDriveObservation; requestedAt?: number; receivedAt?: number;
  bridgeId?: string; connectionIssue: string;
}) {
  const [, refresh] = useState(0);
  const [previousBoard, setPreviousBoard] = useState<{board: ManualDriveBoard; receivedAt: number; bridgeId: string}>();
  const responseDeadline = requestedAt !== undefined && receivedAt !== undefined
    ? monitorResponseDeadline(requestedAt, receivedAt) : 0;
  const now = performance.now();
  const expired = now >= responseDeadline;
  const current = connected && !expired ? observation : undefined;
  const board = current?.board;
  const previousDeadline = previousBoard ? previousBoard.receivedAt + PREVIOUS_BOARD_MS : 0;
  const previous = !board && previousBoard && now < previousDeadline
    && (!bridgeId || bridgeId === previousBoard.bridgeId) ? previousBoard.board : undefined;

  useEffect(() => {
    if (board && bridgeId && receivedAt !== undefined) {
      setPreviousBoard({board, bridgeId, receivedAt});
    } else if (bridgeId) {
      setPreviousBoard(last => last?.bridgeId === bridgeId ? last : undefined);
    }
  }, [board, bridgeId, receivedAt]);
  useEffect(() => {
    const now = performance.now();
    const timers = [responseDeadline, previousDeadline].filter(deadline => deadline > now)
      .map(deadline => setTimeout(() => refresh(n => n + 1), Math.ceil(deadline - now) + 1));
    return () => timers.forEach(clearTimeout);
  }, [responseDeadline, previousDeadline]);

  const row = driveReadout(current);
  const last = previous ? driveReadout({board: previous, joy: null, board_reason: '', joy_reason: ''}) : null;
  const shown = last ?? row;
  const output = board?.source === 'cdc0';
  const observationStatus = !connected ? '監視未接続'
    : expired || !board ? '基板の更新待ち' : output ? '基板出力を受信中' : '基板状態を受信中';
  const delta = output && current?.joy && Number.isFinite(board.stamp) && Number.isFinite(current.joy.stamp)
    ? Math.round(Math.abs(board.stamp - current.joy.stamp) * 1000) : null;

  return <section className="content-card manual-drive-panel" aria-label="手動走行モニター">
    <div className="manual-drive-heading"><h3>手動走行モニター</h3><small>{observationStatus}</small></div>
    <div className="manual-drive-sources">
      <div><span>{last ? '前回の操作権スイッチ' : '操作権スイッチの選択'}</span><strong>{shown.ch3}</strong>
        <small>{shown.ch3Pulse !== null ? `${shown.ch3Pulse} µs` : shown.ch3Raw !== null ? `CH${shown.authorityChannel} · ${shown.ch3Raw} S.BUS raw` : '—'}</small>
      </div>
      <div><span>{last ? '前回の操作元' : '現在の操作元'}</span><strong>{shown.route}</strong>
      </div>
    </div>
    <table className="manual-drive-signals">
      <thead><tr><th scope="col">操作</th><th scope="col">DualSense 入力 <small>正規化 −1〜+1</small></th>
        <th scope="col">Pico 報告 PWM <small>パルス幅 µs</small></th></tr></thead>
      <tbody>{[
        {axis:'操舵', input:row.steering, actuator:'サーボ', pwm:row.servo},
        {axis:'スロットル', input:row.throttle, actuator:'ESC', pwm:row.esc},
      ].map(({axis,input,actuator,pwm}) => <tr key={axis}><th scope="row">{axis}</th>
        <td>{axisText(input)}</td><td><span>{actuator}</span> {pwm === null ? '—' : pwm + ' µs'}</td></tr>)}</tbody>
    </table>
    <details className="manual-drive-diagnostics"><summary>受信状態の詳細</summary>
      <div>
        {connectionIssue && <p className="drive-note">{connectionIssue}</p>}
        {expired && connected && <p className="drive-note">監視応答の更新が途切れました。</p>}
        {delta !== null && <p className="drive-note">入力と基板の観測時刻差 {delta} ms</p>}
        {current?.joy_reason && !current.joy && <p className="drive-note">{current.joy_reason}</p>}
        {current?.board_reason && <p className="drive-note">{current.board_reason}</p>}
        {output && board.pwm_enabled === false && <p className="drive-note">基板の PWM 出力は無効です。</p>}
        {current && !output && <p className="drive-note">PWM の監視には Jetson の <code>joy-drive</code> または <code>manual</code> を使います。</p>}
      </div>
    </details>
  </section>;
}
