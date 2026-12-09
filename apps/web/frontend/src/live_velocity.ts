import type { LiveVelocity } from './workspace_types';

export type VelocityMetric = 'linear_mps' | 'angular_rps';
export type VelocitySeries = [time: number, value: number][][];

interface Point {
  time: number;
  linear_mps: number;
  angular_rps: number;
  stream: string;
  breakBefore: boolean;
}
interface History { points: Point[]; gap: boolean }

export const EMPTY_VELOCITY_HISTORY: History = { points: [], gap: true };

export function updateVelocityHistory(history: History, sample?: LiveVelocity | null, stream?: string): History {
  if (!sample || sample.stale || !stream || typeof sample.stamp !== 'number' || !Number.isFinite(sample.stamp) || sample.stamp < 0 ||
      typeof sample.age_s !== 'number' || !Number.isFinite(sample.age_s) || sample.age_s < 0) {
    return history.gap ? history : { ...history, gap: true };
  }
  const last = history.points.at(-1), time = sample.stamp;
  if (last?.time === time && last.stream === stream) return history;
  const points = last && time < last.time ? [] : history.points.slice(-239);
  const breakBefore = !last || history.gap || stream !== last.stream || time - last.time > 5;
  return { points: [...points, { time, stream, breakBefore, linear_mps: sample.linear_mps, angular_rps: sample.angular_rps }], gap: false };
}

export function velocitySegments(history: History, metric: VelocityMetric): VelocitySeries {
  const segments: VelocitySeries = [];
  let segment: VelocitySeries[number] | undefined;
  for (const row of history.points) {
    const value = row[metric];
    if (!Number.isFinite(value)) { segment = undefined; continue; }
    if (!segment || row.breakBefore) {
      segment = [];
      segments.push(segment);
    }
    segment.push([row.time, value]);
  }
  return segments;
}
