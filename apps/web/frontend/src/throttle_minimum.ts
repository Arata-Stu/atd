export type ThrottleMinimum = {reference_forward_us: number; start_min: number; sustain_min: number};
export const measuredMinimum = {forwardUs: '1000', startUs: '1484', sustainUs: '1484'};

export function minimumFromPwm({forwardUs, startUs, sustainUs}: typeof measuredMinimum): ThrottleMinimum | null {
  const ref = Number(forwardUs), start = Number(startUs), sustain = Number(sustainUs);
  if (![ref, start, sustain].every(Number.isInteger) ||
      !(1000 <= ref && ref <= start && start <= sustain && sustain < 1500)) return null;
  // Rev6 truncates the PWM offset after receiving a command in thousandths.
  const command = (us: number) => Math.ceil((1500 - us) * 1000 / (1500 - ref)) / 1000;
  return {reference_forward_us: ref, start_min: command(start), sustain_min: command(sustain)};
}

export function minimumToPwm(value?: ThrottleMinimum): typeof measuredMinimum {
  if (!value) return measuredMinimum;
  const span = 1500 - value.reference_forward_us;
  const pwm = (amount: number) => String(1500 - Math.floor(Math.round(amount * 1000) * span / 1000));
  return {forwardUs: String(value.reference_forward_us), startUs: pwm(value.start_min), sustainUs: pwm(value.sustain_min)};
}
