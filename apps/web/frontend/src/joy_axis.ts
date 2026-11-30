export interface AxisBinding {
  code: number;
  mode: 'bipolar' | 'unipolar';
  negative: number;
  center: number;
  positive: number;
  deadzone: number;
}

// Match atd_joy's AxisBinding for the browser-only calibration preview.
export function previewJoyAxis(rawAxes: number[], binding?: AxisBinding): number | undefined {
  if (!binding) return undefined;
  const { code, mode, center, negative, positive, deadzone } = binding;
  const raw = rawAxes[code];
  if (!Number.isFinite(raw) || ![center, negative, positive].every(value => Number.isFinite(value) && Math.abs(value) <= 1) ||
      !Number.isFinite(deadzone)) return undefined;
  const positiveRange = positive - center;
  const negativeRange = negative - center;
  if (Math.abs(positiveRange) < 1e-6 || deadzone < 0 || deadzone >= 1 ||
      (mode === 'bipolar' && negativeRange * positiveRange >= -1e-6)) return undefined;

  const ratio = (raw - center) / positiveRange;
  const signed = mode === 'bipolar' && ratio < 0 ? -(raw - center) / negativeRange : ratio;
  const value = Math.max(mode === 'unipolar' ? 0 : -1, Math.min(1, signed));
  if (Math.abs(value) <= deadzone) return 0;
  return Math.sign(value) * (Math.abs(value) - deadzone) / (1 - deadzone);
}
