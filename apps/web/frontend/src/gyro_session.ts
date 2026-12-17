export type Axis = [number, number, number];
export type Stats = {
  count: number; mean: Axis; sd: Axis; duration_s: number; max_gap_ms: number;
  peak_rad_s: number; asic_c: number | null; issues: string[];
};
export type GyroWindow = Stats & {index: number; offset_s: number};
export type Measurement = {
  edge?: 'start' | 'end'; offset_s?: number;
  limits: {min_samples:number; gap_ms:number; sd_rad_s:number; peak_rad_s:number; mean_span_rad_s:number};
  measurement_id: string; source: string; serial: string | null; topic: string; frame: string;
  start_ns: string; end_ns: string; windows: GyroWindow[]; stats: Stats;
};
export type Summary = Pick<Measurement, 'source' | 'serial' | 'start_ns' | 'end_ns' | 'stats'> & {id: string};
export type LiveStatus = {
  session: string | null; latest_ns: string | null; latest: Stats | null;
  message: string; available_s: number; serial: string | null;
};
export type Capture = {session: string; first: string; last: string; elapsed: number};

// ROS 時刻は整数 ns のまま差を取る。ポーリングの回数やブラウザの経過時間に依存しない。
export function observe(previous: Capture | null, status: Pick<LiveStatus, 'session' | 'latest_ns'>): Capture | null {
  const {session, latest_ns} = status;
  if (!session || !latest_ns) {
    if (previous) throw Error('ジャイロの配信が途切れました。接続と TF を確認し、計測し直してください。');
    return null;
  }
  if (previous && (previous.session !== session || BigInt(latest_ns) < BigInt(previous.last))) {
    throw Error('接続先またはセンサー時刻が変わりました。計測し直してください。');
  }
  const first = previous?.first ?? latest_ns;
  return {session, first, last:latest_ns, elapsed:Number(BigInt(latest_ns)-BigInt(first))/1e9};
}

export function usableWindows(windows: Pick<GyroWindow,'index'|'issues'>[]) {
  return windows.filter(w => !w.issues.length).map(w => w.index);
}

export function biasOption(stats: Pick<Stats,'issues' | 'mean'>, xyz=false) {
  if (stats.issues.length || !stats.mean.every(Number.isFinite)) return '';
  const [x, y, z] = stats.mean.map(v=>Number(v.toFixed(9)));
  const prefix = xyz ? `--dof 6 --gyro-axes xyz --bias-x-rad-s=${x} --bias-y-rad-s=${y} ` : '';
  return prefix + '--bias-rad-s=' + z;
}
