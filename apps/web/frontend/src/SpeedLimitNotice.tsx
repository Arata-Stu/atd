import { useEffect, useState } from 'react';
import { autoSpeedLimit } from './auto_drive_view';
import type { AutoObservation } from './auto_drive_view';
import { clockText } from './live_timing';

export function SpeedLimitNotice({data, requestStart}: {data: AutoObservation; requestStart: number}) {
  const [, refresh] = useState(0);
  const report = autoSpeedLimit(data, Math.max(0, performance.now() - requestStart) / 1000);
  const deadline = report?.refreshIn;
  useEffect(() => {
    if (deadline == null) return;
    const timer = setTimeout(() => refresh(n => n + 1), Math.ceil(deadline * 1000) + 1);
    return () => clearTimeout(timer);
  }, [data, deadline]);
  if (!report) return null;
  const {limit, overspeed, kind, stamp} = report;
  const past = kind === 'recent' || kind === 'past-stop';
  return <div className="speed-limit-notice" data-level={past ? 'past' : overspeed ? 'stop' : 'limited'}
    role="status" aria-label="速度制限の状態">
    <strong>{overspeed ? (past ? '直近の過速度停止要求' : '過速度で停止要求') :
      (past ? '直近の速度制限' : '速度制限中')}</strong>
    {overspeed && <span>推定 {overspeed.estimated_mps.toFixed(2)} m/s ／ 起動時上限 {overspeed.cap_mps.toFixed(2)} m/s</span>}
    {limit?.target_limited && <span>目標速度　計画 {limit.planned_mps.toFixed(2)} → 上限 {limit.cap_mps.toFixed(2)} m/s</span>}
    {limit?.forward_output_limited && <span>前進スロットル　{limit.cap_mps.toFixed(2)} m/s の校正出力で制限</span>}
    {(past || overspeed) && <time>{clockText(stamp)}</time>}
  </div>;
}
