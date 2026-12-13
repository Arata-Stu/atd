import type { PropoState } from './propo_profile';

export type Axis = 'steering' | 'throttle';
export type RawPoints = [number, number, number];
export interface ReceiverProfile {
  schema: 'atd.receiver.v2';
  steering: RawPoints;
  throttle: RawPoints;
  steering_deadband: number;
  throttle_deadband: number;
  servo_min_us: number;
  servo_neutral_us: number;
  servo_max_us: number;
  esc_min_us: number;
  esc_max_us: number;
}
export interface PicoCalibration {
  revision: number; generation: number; dirty: boolean; profile: ReceiverProfile;
}
export type CalibrationAction = 'apply' | 'save' | 'reset' | 'restore';
export const receiverDefaults: ReceiverProfile = {
  schema: 'atd.receiver.v2', steering: [172, 992, 1811], throttle: [172, 992, 1811],
  steering_deadband: 0, throttle_deadband: 0,
  servo_min_us: 1000, servo_neutral_us: 1500, servo_max_us: 2000, esc_min_us: 1000, esc_max_us: 2000,
};

function integer(value: number, min: number, max: number) {
  return Number.isInteger(value) && value >= min && value <= max;
}

export function receiverIssue(profile: ReceiverProfile): string {
  if (profile?.schema !== receiverDefaults.schema || Object.keys(profile).length !== Object.keys(receiverDefaults).length)
    return 'atd.receiver.v2 または旧版 v1 の設定ファイルを指定してください。';
  for (const axis of ['steering', 'throttle'] as const) {
    const points = profile[axis];
    const label = axis === 'steering' ? 'CH1' : 'CH2';
    if (!Array.isArray(points) || points.length !== 3 ||
        !points.every(v => integer(v, 0, 2047)) || !(points[0] < points[1] && points[1] < points[2]))
      return label + ' は 0〜2047 の整数で、最小 < 中立 < 最大にしてください。';
    const band = profile[`${axis}_deadband`];
    if (!integer(band, 0, 255) || points[1] - band <= points[0] || points[1] + band >= points[2])
      return label + ' の不感帯は片側 0〜255 raw の整数で、中立から両端までの幅より小さくしてください。';
  }
  const {servo_min_us, servo_neutral_us, servo_max_us, esc_min_us, esc_max_us} = profile;
  if (!integer(servo_min_us, 1000, 1499) || !integer(servo_max_us, 1501, 2000)
      || !integer(servo_neutral_us, servo_min_us + 1, servo_max_us - 1))
    return '操舵は 1000〜2000 µs の整数で、直進 PWM と 1500 µs が最小・最大の内側になるようにしてください。';
  if (!integer(esc_min_us, 1000, 1499) || !integer(esc_max_us, 1501, 2000))
    return 'ESC は前進 1000〜1499 µs、制動・後退 1501〜2000 µs の整数にしてください。';
  return '';
}

export function sameReceiver(a: ReceiverProfile, b: ReceiverProfile) {
  return (Object.keys(receiverDefaults) as (keyof ReceiverProfile)[]).every(key =>
    key === 'steering' || key === 'throttle' ? a[key].every((v, i) => v === b[key][i]) : a[key] === b[key]);
}

export function boardProfile(raw?: number[], servo?: number): ReceiverProfile | null {
  if (!Array.isArray(raw) || raw.length !== 6 || servo === undefined) return null;
  const profile: ReceiverProfile = {...receiverDefaults, steering: [raw[0], raw[1], raw[2]],
    throttle: [raw[3], raw[4], raw[5]], servo_neutral_us: servo};
  return receiverIssue(profile) ? null : profile;
}

export function parseReceiver(text: string): ReceiverProfile {
  const value = JSON.parse(text);
  const profile = value?.schema === 'atd.receiver.v1' && Object.keys(value).length === 4
    ? {...receiverDefaults, steering: value.steering, throttle: value.throttle, servo_neutral_us: value.servo_neutral_us}
    : value;
  const issue = receiverIssue(profile);
  if (issue) throw Error(issue);
  return profile;
}

// 旧ビルドでは不感帯と出力端点を指定できない。非標準値を黙って落とさない。
export function legacyReceiver(profile: ReceiverProfile) {
  const {steering, throttle, servo_neutral_us} = profile;
  if (receiverIssue(profile) || !sameReceiver(profile, {...receiverDefaults, steering, throttle, servo_neutral_us})) return null;
  return {schema: 'atd.receiver.v1', steering, throttle, servo_neutral_us};
}

export function validCalibration(value?: PicoCalibration): value is PicoCalibration {
  return !!value && integer(value.revision, 0, 0xffffffff) && integer(value.generation, 0, 0xffffffff)
    && typeof value.dirty === 'boolean' && !receiverIssue(value.profile);
}

export function calibrationWriteIssue(board: PropoState['board'], bridgeId?: string) {
  if (!bridgeId || !board?.instance_id || !board.serial || !board.connected || !board.streaming
      || board.stale !== false || board.telemetry?.stale !== false) return 'Pico の新しい基板情報を待っています。';
  if (!validCalibration(board.calibration)) return '校正値の書き込みに対応した Pico と Jetson の基板情報が必要です。';
  const {power_ready, vbec_mv, active_path} = board.telemetry;
  if (power_ready !== false || !integer(vbec_mv ?? NaN, 0, 999) || (active_path !== 0 && active_path !== 3))
    return '書き込みには BEC 電源を切り、Pico を USB 接続したまま待機させてください。';
  return '';
}

export function pwmLimits(profile: ReceiverProfile, axis: Axis): RawPoints {
  return axis === 'steering' ? [profile.servo_min_us, profile.servo_neutral_us, profile.servo_max_us]
    : [profile.esc_min_us, 1500, profile.esc_max_us];
}

// Rev6 と同じく raw の小さい側から整数に丸める。操舵は補正後に可動範囲に制限する。
export function receiverPulse(profile: ReceiverProfile, axis: Axis, raw: number): number {
  const [lo, mid, hi] = profile[axis];
  const band = profile[`${axis}_deadband`];
  const [min, center, max] = pwmLimits(profile, axis);
  const left = mid - band, right = mid + band;
  const lowSpan = axis === 'steering' ? 500 : center - min;
  const highSpan = axis === 'steering' ? 500 : max - center;
  const pulse = raw < left
    ? center - lowSpan + Math.round((Math.max(lo, raw) - lo) * lowSpan / (left - lo))
    : raw > right ? center + Math.round((Math.min(hi, raw) - right) * highSpan / (hi - right)) : center;
  return Math.min(max, Math.max(min, pulse));
}

export function pwmComparison(profile: ReceiverProfile, axis: Axis, target: number) {
  if (receiverIssue(profile)) return null;
  const [min, center, max] = pwmLimits(profile, axis);
  if (!integer(target, min, max)) return null;
  const [lo, mid, hi] = profile[axis];
  const band = profile[`${axis}_deadband`];
  const span = axis === 'steering' ? 500 : target < center ? center - min : max - center;
  const edge = mid + Math.sign(target - center) * band;
  const raw = target === center ? mid : target === min ? lo : target === max ? hi :
    Math.round(edge + (target - center) * (target < center ? edge - lo : hi - edge) / span);
  const pulse = receiverPulse(profile, axis, Math.min(hi, Math.max(lo, raw)));
  // JPB1 は操舵が補正済みの絶対 PWM、ESC が端点に対する千分率。整数除算を逆算する。
  const milli = axis === 'steering' ? (target - 1500) * 2
    : Math.sign(1500 - target) * Math.ceil(Math.abs(target - 1500) * 1000 / span);
  const host = axis === 'steering' ? 1500 + Math.trunc(milli / 2)
    : 1500 - Math.sign(milli) * Math.floor(Math.abs(milli) * span / 1000);
  return {raw: Math.min(hi, Math.max(lo, raw)), pulse, host, normalized: milli / 1000, delta: pulse - host};
}
