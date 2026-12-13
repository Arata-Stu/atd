import type { PicoTelemetry } from './propo_profile';

export type Sample = [number, number, number, number, number]; // board_us, sequence, sbus_frames, CH1, CH2
export interface Trace {
  source: string; fullRate: boolean; after: number; rows: Sample[]; done: boolean; error?: string;
}

export function receiverSamples(telemetry: PicoTelemetry | null | undefined, samples?: number[][]): Sample[] {
  if (!telemetry) return [];
  const rows = samples ?? [[telemetry.board_us, telemetry.sequence, telemetry.sbus_frames, ...telemetry.channels.slice(0, 2)]];
  if (!Array.isArray(rows) || !rows.every(row => Array.isArray(row) && row.length === 5
      && row.every((n, i) => typeof n === 'number' && Number.isSafeInteger(n) && n >= 0
        && (i === 0 || n <= (i > 2 ? 2047 : 0xffffffff))))) return [];
  return rows as Sample[];
}

export function advanceTrace(trace: Trace, source: string, rows: Sample[], fullRate: boolean): Trace {
  if (trace.done || trace.error) return trace;
  if (source !== trace.source || fullRate !== trace.fullRate || !rows.length)
    return {...trace, error: '受信を確認できないため中断しました。接続とプロポを確認して再測定してください。'};
  const points = trace.rows.slice();
  let last = points.at(-1);
  if (rows.at(-1)![0] < (last?.[0] ?? trace.after))
    return {...trace, error: '基板の時刻が戻りました。再測定してください。'};
  for (const row of rows) {
    if (row[0] <= (last?.[0] ?? trace.after)) continue; // 複数の応答にまたがる重複を除外
    if (last && (row[0] - last[0] > 300000 || (fullRate && (row[1] - last[1] >>> 0) !== 1)))
      return {...trace, rows: points, error: '測定区間に欠落があります。入力を一定に保って再測定してください。'};
    points.push(row);
    last = row;
    if (row[0] - points[0][0] >= 5000000) return {...trace, rows: points, done: true};
  }
  return points.length === trace.rows.length ? trace : {...trace, rows: points};
}

export function traceStats(rows: Sample[], col: 3 | 4) {
  const values = rows.map(row => row[col]).sort((a, b) => a - b);
  const min = values[0], max = values[values.length - 1], mid = values.length >> 1;
  const median = (values[mid] + values[(values.length - 1) >> 1]) / 2;
  const center = Math.round(median);
  return {min, max, median, center, range: max - min, band: Math.max(max - center, center - min)};
}

export function traceCsv(rows: Sample[]): string {
  return ['elapsed_us,board_us,sequence,sbus_frames,ch1_raw,ch2_raw',
    ...rows.map(row => [row[0] - rows[0][0], ...row].join(','))].join('\n') + '\n';
}
