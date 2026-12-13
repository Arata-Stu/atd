import type { VehicleIdentity } from './vehicle_profile';

export const ACTIONS = {
  forward: '前進', brake: '制動', wait_stopped: '停止確認', neutral: 'ニュートラル', reverse: '後退',
} as const;
export type EscAction = keyof typeof ACTIONS;
export const ACTION_HELP: Record<EscAction, string> = {
  forward: '前進指令を指定した時間だけ送ります。',
  brake: '前進中に制動指令を送ります。続けて制動の強さを変更することもできます。',
  wait_stopped: '直前の制動を維持し、停止が確認できたら次へ進みます。時間欄は確認の期限です。',
  neutral: 'スロットル指令をゼロに戻します。この操作だけでは停止は確認されません。',
  reverse: '停止確認後、ニュートラルを挟んで送る後退指令です。',
};
export type TrialStep = {action: EscAction; duration_s: number; level?: number};
export type DraftStep = {key: number; action: EscAction; duration: string; level: string};
export type TrialStatus = 'queued' | 'running' | 'cancel_requested' | 'succeeded' | 'failed' | 'cancelled';
export interface EscObservation {
  status: TrialStatus; step_index: number | null;
  esc_state: string; throttle: number | null; pwm_us: number | null; message: string;
}
export interface EscTrial extends EscObservation {
  id: string; steps: TrialStep[]; state_history?: (EscObservation & {updated_at: number})[];
  esc_limits_us?: [number, number] | null;
  requested_pwm_us?: number | null; pwm_observed?: boolean | null; feedback_stale?: boolean; stop_evidence?: string;
  ui_start?: {permit: string; requested: boolean};
  calibration?: 'tble-04sr'; confirmed_point?: number; step_elapsed_s?: number;
  ui_visual_stop?: boolean;
  ui_stopped_step?: number;
}
export interface EscStatus {
  connected?: boolean; enabled: boolean; identity?: VehicleIdentity; availability?: unknown; message?: string; trial: EscTrial | null;
}
export const TRIAL_LABELS: Record<TrialStatus, string> = {
  queued: '開始待ち', running: '実行中', cancel_requested: '中止要求中',
  succeeded: '完了', failed: '失敗', cancelled: '中止済み',
};
export const STATE_LABELS: Record<string, string> = {
  neutral: 'ニュートラル', forward: '前進', braking: '制動中', wait_stopped: '停止確認待ち',
  stopped_braking: '停止確認済み・制動中', neutral_after_stop: '停止確認後のニュートラル', reverse: '後退',
  unknown: '不明',
};
export const ACTIVE_TRIAL = new Set<TrialStatus>(['queued', 'running', 'cancel_requested']);
export const needsLevel = (action: EscAction) => action === 'forward' || action === 'reverse' || action === 'brake';
export const signedThrottle = (n: number) => (n > 0 ? '+' : '') + n.toFixed(3);

export const EXAMPLE_STEPS: TrialStep[] = [
  {action: 'forward', level: .15, duration_s: 1}, {action: 'brake', level: .15, duration_s: .3},
  {action: 'wait_stopped', duration_s: 10}, {action: 'neutral', duration_s: .3},
  {action: 'reverse', level: .12, duration_s: .5}, {action: 'neutral', duration_s: .5},
];

export function draftStep(key: number, step: TrialStep): DraftStep {
  return {key, action: step.action, level: String(step.level ?? .15), duration: String(step.duration_s)};
}

type DraftState = 'neutral' | 'forward' | 'braking' | 'stopped_braking' | 'neutral_after_stop' | 'reverse';

// Preview the same transitions as EscState, assuming a planned stop is later confirmed.
function nextState(state: DraftState, action: EscAction): DraftState | null {
  switch (action) {
    case 'forward': return 'forward';
    case 'brake': return state === 'forward' || state === 'braking' ? 'braking' : null;
    case 'wait_stopped': return state === 'braking' ? 'stopped_braking' : null;
    case 'neutral': return state === 'stopped_braking' || state === 'neutral_after_stop' ? 'neutral_after_stop' : 'neutral';
    case 'reverse': return state === 'neutral_after_stop' || state === 'reverse' ? 'reverse' : null;
  }
}

function transitionIssue(state: DraftState, action: EscAction): string {
  if (action === 'brake') return '制動の前に前進を入れてください。制動中に続けて制動することもできます。';
  if (action === 'wait_stopped') return '停止確認は制動の直後に置いてください。間にニュートラルを入れると制動が解除されます。';
  if (state === 'stopped_braking') return '後退の直前にニュートラルを入れてください。';
  if (state === 'braking') return '後退の前に停止確認 → ニュートラルを入れてください。';
  return '後退には前進 → 制動 → 停止確認 → ニュートラルの順が必要です。';
}

export function trialPlan(draft: DraftStep[]): {steps: TrialStep[]; issue: string; invalidIndex: number | null; states: DraftState[]} {
  if (draft.length < 1 || draft.length > 128)
    return {steps: [], issue: '1〜128 個のステップを設定してください。', invalidIndex: null, states: []};
  const steps: TrialStep[] = [];
  const states: DraftState[] = [];
  let state: DraftState = 'neutral';
  for (const [i, row] of draft.entries()) {
    const invalid = (message: string) => ({steps: [], issue: `ステップ ${i + 1} · ${message}`, invalidIndex: i, states});
    const duration_s = Number(row.duration), level = Number(row.level);
    if (!Number.isFinite(duration_s) || duration_s < .02 || duration_s > 300)
      return invalid('時間は 0.02〜300 秒で指定してください。');
    if (needsLevel(row.action) && (!Number.isFinite(level) || level <= 0 || level > 1))
      return invalid('強度は 0 より大きく 1 以下で指定してください。');
    if (needsLevel(row.action) && level * 1000 < 1.5)
      return invalid('指令は基板の PWM 分解能 1 µs を下回ります。');
    const next = nextState(state, row.action);
    if (!next) return invalid(transitionIssue(state, row.action));
    state = next;
    states.push(state);
    steps.push(needsLevel(row.action) ? {action: row.action, duration_s, level} : {action: row.action, duration_s});
  }
  return {steps, issue: '', invalidIndex: null, states};
}

export function stepCommand(step: TrialStep): string {
  if (step.action === 'wait_stopped') return '制動を維持';
  if (step.action === 'neutral') return '0.000';
  if (step.level === undefined) return '—';
  return signedThrottle(step.action === 'forward' ? step.level : -step.level);
}


export function escLimits(value: EscTrial['esc_limits_us']) {
  if (!Array.isArray(value) || value.length !== 2 || !value.every(Number.isInteger)
      || value[0] < 1000 || value[0] >= 1500 || value[1] <= 1500 || value[1] > 2000) return null;
  return value;
}

export function trialPwm(throttle: number | null, limits: EscTrial['esc_limits_us']) {
  const ends = escLimits(limits);
  if (!ends || throttle === null || !Number.isFinite(throttle) || Math.abs(throttle) > 1) return null;
  // Python runner の round と同じく、千分率のちょうど中間は偶数側に丸める。
  const scaled = throttle * 1000, lower = Math.floor(scaled);
  const milli = scaled - lower === .5 && lower % 2 === 0 ? lower : Math.round(scaled);
  return 1500 - Math.trunc(milli * (milli > 0 ? 1500 - ends[0] : ends[1] - 1500) / 1000);
}

export function stepPwms(steps: TrialStep[], limits: EscTrial['esc_limits_us']) {
  let last: number | null = null;
  return steps.map(step => {
    if (step.action !== 'wait_stopped') {
      const value = step.action === 'neutral' ? 0 : (step.action === 'forward' ? 1 : -1) * (step.level ?? NaN);
      last = trialPwm(value, limits);
    }
    return last;
  });
}

export function highPoints(limits: EscTrial['esc_limits_us']) {
  const ends = escLimits(limits);
  return [
    {label: '中立', pwm: 1500, check: '中立で SET を長押しし、赤点灯で離します。赤点滅を確認してください。', next: '赤点滅を確認 → 前進端へ'},
    {label: '前進端', pwm: ends?.[0] ?? null, check: 'SET を一度押し、赤の 2 回点滅を確認してください。', next: '赤の 2 回点滅を確認 → 制動端へ'},
    {label: '制動端', pwm: ends?.[1] ?? null, check: 'SET を一度押し、LED の消灯を確認してください。', next: '消灯を確認 → 中立に戻す'},
    {label: '中立復帰', pwm: 1500, check: '中立出力を確認して HOST を解除します。', next: ''},
  ];
}

export function pwmMatches(trial: EscTrial) {
  const pwm = trialPwm(trial.throttle, trial.esc_limits_us);
  return pwm !== null && trial.pwm_observed === true && trial.feedback_stale === false
    && trial.requested_pwm_us === pwm && trial.pwm_us === pwm;
}

export function canConfirmPoint(trial: EscTrial | null) {
  if (trial?.calibration !== 'tble-04sr' || trial.status !== 'running' || trial.step_index === null) return false;
  const point = highPoints(trial.esc_limits_us)[trial.step_index];
  return !!point?.next && pwmMatches(trial) && trial.confirmed_point !== trial.step_index
    && trial.pwm_us === point.pwm;
}
