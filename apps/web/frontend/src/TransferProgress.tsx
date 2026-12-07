import { bytes } from './api';
import type { Job } from './types';

export function TransferProgress({ job }: { job?: Job }) {
  if (!job || (job.action !== 'pull' && job.action !== 'push')) return null;
  const active = job.status === 'running' || job.status === 'starting';
  const progress = job.transfer_progress;
  const batch = job.transfer_batch;
  if (!active) {
    if (!batch) return null;
    const records = Array.isArray(job.result?.records) ? job.result.records.length : 0;
    const failures = Array.isArray(job.result?.failures) ? job.result.failures.length : 0;
    return <div className="transfer-progress">受信済み {records} / {batch.count} 件{failures ? ` · 失敗 ${failures} 件` : ''}</div>;
  }
  const phase = progress?.phase;
  const total = progress?.total_bytes ?? 0;
  const done = progress?.transferred_bytes ?? 0;
  const rate = progress?.bytes_per_second;
  const percentage = total > 0 ? Math.min(100, Math.floor(done / total * 100)) : 0;
  const remaining = phase === 'copying' && rate && rate > 0 && total > done ? Math.ceil((total - done) / rate) : null;
  const phaseLabel = phase === 'copying' ? '転送中' : phase === 'verifying' ? job.message || '転送済み・照合中'
    : phase === 'preparing' && job.message ? job.message : '準備中';
  return <div className="transfer-progress">
    <div className="transfer-progress-line">
      <strong>{job.cancel_requested ? '停止要求中' : phaseLabel}</strong>
      {batch && <span>{batch.index} / {batch.count} 件目 · {batch.target}</span>}
    </div>
    {total > 0 && <>
      <progress max={total} value={done} aria-label="SCP 転送の進捗"/>
      <div className="transfer-progress-line">
        <span>{percentage}% · {bytes(done)} / {bytes(total)}</span>
        {phase === 'copying' && <span>{rate == null ? '速度計測中' : `${bytes(rate)}/s`}
          {remaining !== null && ` · 残り約 ${remaining < 60 ? remaining + ' 秒' : Math.ceil(remaining / 60) + ' 分'}`}</span>}
      </div>
    </>}
  </div>;
}
