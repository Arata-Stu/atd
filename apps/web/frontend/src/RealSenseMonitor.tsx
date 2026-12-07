import type { RealSenseStatus } from './workspace_types';

const streamNames: Record<string, string> = {
  infra1: '左 IR', infra2: '右 IR', color: 'RGB', accel: '加速度', gyro: 'ジャイロ', depth: 'Depth',
};
const levelNames = ['受信中', '不連続', '受信途絶', '待機中'];

export function RealSenseMonitor({data, expired, enabled}: {
  data?: RealSenseStatus | null; expired: boolean; enabled: boolean;
}) {
  const message = !enabled ? '表示を一時停止しています。' : !data ? 'D455 の診断を待っています。'
    : expired ? 'D455 の診断更新が途絶えています。' : 'D455 の診断を受信中';
  const streams = new Map((enabled && !expired ? data?.streams : [])?.map(row => [row.stream, row]));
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
  </section>;
}
