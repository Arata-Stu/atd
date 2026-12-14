import type { EmitterReport, RealSenseStatus } from './workspace_types';

export const streamNames: Record<string, string> = {
  infra1: '左 IR', infra2: '右 IR', color: 'RGB', accel: '加速度', gyro: 'ジャイロ', depth: 'Depth',
};
const levelNames = ['受信中', '不連続', '受信途絶', '待機中'];

function EmitterMonitor({data, fps}: {data: EmitterReport; fps: number}) {
  const {window: w, counts, history, last} = data;
  const issue = w && (w.repeats || w.unknown || w.mismatch || w.gaps || w.incomplete || w.late);
  const state = !w ? '集計待ち' : w.unknown ? 'メタデータ不足' : w.mismatch ? '発光情報が不一致' :
    w.repeats ? '同じ発光状態が連続' : issue ? '不連続あり' :
    w.checks && w.on && w.off && w.stereo && w.depth ? '交互を確認' : '判定保留';
  const num = (v?: number | null) => v == null ? '—' : v.toFixed(1);
  const percent = (v?: number | null) => v == null ? '—' : num(100*v) + '%';
  return <div className="emitter-debug">
    <header><strong>交互発光 · メタデータ</strong>
      <span className={issue ? 'warn' : ''}>{state}</span>
      <span>機器フレーム #{last ?? '—'}</span></header>
    <div className="emitter-trace" aria-label="発光履歴（右が最新）">
      {Array.from(history, (bit,i) => <span key={i} data-phase={bit}>{bit}</span>)}
    </div>
    <p>直近32記号 · 右が最新　0 消灯　1 点灯　− 欠番　? 不明・重複　X 左右IRとDepthの不一致</p>
    <div className="emitter-metrics">
      <div><b>左右IR（OFF）</b><strong>{num(w?.stereo_hz)} Hz</strong>IR差分 {num(w?.off_ir)} · 有効Depth {percent(w?.off_valid)}</div>
      <div><b>Depth（ON）</b><strong>{num(w?.depth_hz)} Hz</strong>IR差分 {num(w?.on_ir)} · 有効Depth {percent(w?.on_valid)}</div>
      <div><b>直近の診断区間</b><strong>{w ? w.checks-w.repeats : '—'} / {w?.checks ?? '—'} 回切替</strong>
        ON {w?.on ?? '—'} · OFF {w?.off ?? '—'} · 同状態連続 {w?.repeats ?? '—'}</div>
    </div>
    <p>起動後の累計　同状態連続 {counts.repeats} / {counts.checks}　不明 {counts.unknown}　不一致 {counts.mismatch}　
      欠番 {counts.gaps}　未完の組 {counts.incomplete}　遅着・重複 {counts.late}</p>
    {counts.unknown > 0 && <p className="warn">機器番号なし {counts.missing_id}　発光状態不明　
      左IR {counts.unknown_left} · 右IR {counts.unknown_right} · Depth {counts.unknown_depth}</p>}
    <p>選別時点の目安は各 {fps/2} Hz。左IRの隣接画素の平均絶対差とDepth有効率は選別前の間引き標本です。
      メタデータと実際の発光が一致するかは、静止した同一場面で両者を比較してください。</p>
  </div>;
}

export function RealSenseMonitor({data, expired, enabled}: {
  data?: RealSenseStatus | null; expired: boolean; enabled: boolean;
}) {
  const message = !enabled ? '表示を一時停止しています。' : !data ? 'D455 の診断を待っています。'
    : expired ? 'D455 の診断更新が途絶えています。' : 'D455 の診断を受信中';
  const streams = new Map((enabled && !expired ? data?.streams : [])?.map(row => [row.stream, row]));
  const depth = streams.get('depth');
  return <section className="content-card realsense-monitor" aria-labelledby="realsense-monitor-heading">
    <div className="card-heading"><h3 id="realsense-monitor-heading">RealSense D455</h3>
      <span className="realsense-status" role="status" title={message}>{message}</span>
    </div>
    <div className="candidate-table-wrap">
      <table aria-label="RealSense SDK 入口の受信状態">
        <thead><tr><th scope="col">ストリーム</th><th scope="col">受信 / 設定 [Hz]</th>
          <th scope="col">機器番号の欠番</th><th scope="col">機器時刻の間隔異常</th>
          <th scope="col">GPU マッピング / 検査</th><th scope="col">状態</th></tr></thead>
        <tbody>{Object.entries(streamNames).map(([stream, name]) => {
          const row = streams.get(stream);
          return <tr key={stream}>
            <th scope="row">{name}</th>
            <td>{row ? `${row.received_hz?.toFixed(1) ?? '—'} / ${row.expected_hz}` : '—'}</td>
            <td>{row?.device_counter_frames ? row.missing_counter_slots.toLocaleString() : '—'}</td>
            <td>{row?.device_timestamp_frames ? row.device_timestamp_gaps.toLocaleString() : '—'}</td>
            <td>{row?.gpu_pointer_checks && row.gpu_mapped_frames != null
              ? `${row.gpu_mapped_frames.toLocaleString()} / ${row.gpu_pointer_checks.toLocaleString()}` : '—'}</td>
            <td>{row ? levelNames[row.level] ?? '不明' : '—'}</td>
          </tr>;
        })}</tbody>
      </table>
    </div>
    <p className="small-note">SDK 入口で集計。受信 Hz は診断間の平均、欠番と間隔異常はストリーム開始からの累積です。</p>
    {depth?.emitter && <EmitterMonitor data={depth.emitter} fps={depth.expected_hz}/>}
    {depth?.emitter === null && <p className="small-note">交互発光の診断データが不正です。</p>}
  </section>;
}
