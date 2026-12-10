import type { Job } from './types';

export const ACTIVE = new Set(['starting', 'queued', 'running', 'stopping', 'cancel_requested']);
export const STATUS: Record<string, string> = {
  starting: '開始中', queued: '待機中', running: '実行中', stopping: '停止中', cancel_requested: '停止要求中',
  succeeded: '完了', completed: '完了', failed: '失敗', cancelled: '中止', canceled: '中止',
  interrupted: '中断', orphaned: '要確認',
};

export function historyBoundary(date: string, time: string, end: boolean) {
  if (!date) return end ? Infinity : -Infinity;
  const local = new Date(date + 'T' + (time || '00:00'));
  if (end) {
    if (time) local.setTime(local.getTime() + 60000);
    else local.setDate(local.getDate() + 1);
  }
  return local.getTime() / 1000;
}

function isDuration(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value) && value >= 0;
}

export function jobDurationSeconds({ elapsed_seconds, finished, started, status }: Pick<Job, 'elapsed_seconds' | 'finished' | 'started' | 'status'>) {
  if (isDuration(elapsed_seconds)) return elapsed_seconds;
  if (status === 'interrupted' || !isDuration(started) || !isDuration(finished) || finished < started) return null;
  return finished - started;
}

export function formatJobDuration(seconds: number) {
  if (seconds < 59.95) return `${seconds.toFixed(1)} 秒`;
  const rounded = Math.round(seconds);
  const hours = Math.floor(rounded / 3600);
  const minutes = Math.floor(rounded / 60) % 60;
  const remainder = String(rounded % 60).padStart(2, '0');
  return hours ? `${hours} 時間 ${String(minutes).padStart(2, '0')} 分 ${remainder} 秒` : `${minutes} 分 ${remainder} 秒`;
}

export function jobStageTimings(timings: Job['timings']) {
  return Array.isArray(timings) ? timings.filter(item => typeof item?.label === 'string' && item.label.trim() && isDuration(item.seconds)) : [];
}
