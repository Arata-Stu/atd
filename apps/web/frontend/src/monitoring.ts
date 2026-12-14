export type MonitorTarget = 'jetson' | 'gazebo' | 'notebook';

export interface MonitorSession {
  id: string; profile: string; mode: string; started_ms: number; frames: number;
}

type Measurement = number | null;
interface BudgetCount { count: number; exceeded: number }
export interface Summary {
  count: number; mean: Measurement; p50: Measurement; p95: Measurement; p99: Measurement;
  min: Measurement; max: Measurement; stddev: Measurement; last: Measurement;
  limit_ms?: number; exceeded?: number;
  budget?: { last10: BudgetCount; last60: BudgetCount; session: BudgetCount };
}

export interface Metric {
  name: string; node: string; topic: string; kind: 'receive' | 'publish' | 'process' | 'output';
  pid: number; window_ms: Measurement; count: number; hz: Measurement; ipc: number; dds: number;
  dropped: number; payload_bps: Measurement;
  seq?: number; steady_ns?: number;
  age_ms: Summary | null; duration_ms: Summary | null; period_ms: Summary | null; delivery_ms?: Summary | null;
}

export interface Edge {
  publisher: string; subscriber: string; topic: string; transport: string; evidence: string;
  latency_ms: Measurement; hz: Measurement; reason: string;
  lost_packets?: Measurement; resent_datas?: Measurement; hz_lower_bound?: boolean;
}

export interface Frame {
  session: string; profile: string; mode: string; time_ms: number; index: number;
  metrics: Metric[]; edges: Edge[]; warnings: string[]; diagnostics: string[];
  camera?: {
    stream: string; expected_hz: number; received_hz: Measurement; callback_frames: number;
    device_counter_frames?: number; missing_counter_slots: number;
    device_timestamp_frames?: number; device_timestamp_gaps: number;
  }[] | null;
  load?: {
    cpu_percent: Measurement; gpu_percent: Measurement; ram_used_gib: Measurement; ram_total_gib: Measurement;
    temperature_c: Measurement; power_w: Measurement;
  } | null;
}

export const metricKinds = { receive: '受信', publish: '配信', process: '処理', output: '出力' } as const;

export function finite(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

export function format(value?: Measurement, digits = 2) {
  if (!finite(value)) return '—';
  if (value > 0 && value < 10 ** -digits) return '<' + (10 ** -digits).toFixed(digits);
  return value.toFixed(digits);
}

export function exceedance(value?: {count: number; exceeded?: number}) {
  if (!value) return '—';
  const {count, exceeded} = value;
  if (!Number.isSafeInteger(count) || count <= 0 || exceeded === undefined ||
      !Number.isSafeInteger(exceeded) || exceeded < 0 || exceeded > count) return '—';
  return exceeded + '/' + count + ' (' + format(100 * exceeded / count, 2) + '%)';
}

export function metricKey(m: Metric) {
  return JSON.stringify([m.pid, m.node, m.kind, m.topic, m.name]);
}

export function reception(m: Metric) {
  if (m.kind !== 'receive') return '—';
  if (m.ipc > 0 && m.dds > 0) return 'IPC + DDS';
  if (m.ipc > 0) return 'rclcpp IPC';
  if (m.dds > 0) return 'DDS';
  return '不明';
}

export function pipelineOutputs(metrics: Metric[]) {
  return metrics.filter(m => (m.kind === 'output' || m.kind === 'publish') && m.age_ms && m.age_ms.count > 0);
}

// ブラウザ側の時系列。再接続、再起動、シークを挟んだ記録を連続した値と扱わない。
export function appendFrame(history: Frame[], frame: Frame) {
  const previous = history.at(-1);
  if (!previous || previous.session !== frame.session || frame.index < previous.index ||
      frame.time_ms < previous.time_ms) return [frame];
  if (previous.index === frame.index) return [...history.slice(0, -1), frame];
  return [...history.slice(-59), frame];
}

export function chartSamples(history: Frame[], key: string, field: 'age_ms' | 'duration_ms' | 'delivery_ms') {
  const end = history.at(-1)?.time_ms;
  if (!finite(end)) return [];
  const points: {seconds: number; index: number; value: Measurement; continuous: boolean}[] = [];
  let previous: Metric | undefined;
  for (const frame of history) {
    if (!finite(frame.time_ms) || end - frame.time_ms > 60_000) continue;
    const metric = frame.metrics.find(m => metricKey(m) === key);
    // 集計側と記録側の周期のずれで同じ計測区間が複数回届く場合がある。
    if (finite(metric?.seq) && previous?.seq === metric.seq) continue;
    const value = metric?.[field]?.p99;
    const last = points.at(-1);
    const seconds = (frame.time_ms - end) / 1000;
    const continuous = !!last && last.index + 1 === frame.index && seconds - last.seconds <= 2.5 &&
      (!finite(previous?.seq) || metric?.seq === previous.seq + 1) &&
      (!finite(previous?.steady_ns) || !finite(metric?.steady_ns) || metric.steady_ns > previous.steady_ns);
    points.push({ seconds, index: frame.index, value: finite(value) ? value : null, continuous });
    previous = metric;
  }
  return points;
}
