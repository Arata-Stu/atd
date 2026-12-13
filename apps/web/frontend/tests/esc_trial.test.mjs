import test from 'node:test';
import assert from 'node:assert/strict';
import {
  canConfirmPoint, draftStep, escLimits, EXAMPLE_STEPS, highPoints, pwmMatches, stepCommand, stepPwms, trialPlan, trialPwm,
} from '../src/esc_trial.ts';

const rows = () => EXAMPLE_STEPS.map((s, i) => draftStep(i, s));

test('編集手順を順序通り送り、制動・後退の強度は正で送信し負の指令を表示する', () => {
  const {steps, issue} = trialPlan(rows());
  assert.equal(issue, '');
  assert.deepEqual(steps, EXAMPLE_STEPS);
  assert.deepEqual(steps.map(stepCommand), ['+0.150', '-0.150', '制動を維持', '0.000', '-0.120', '0.000']);
});

test('動作を変更した際に以前の強度をニュートラル／停止確認のリクエストへ持ち込まない', () => {
  const [forward, brake, wait, neutral] = rows();
  assert.deepEqual(trialPlan([{...neutral, level: 'invalid'}]).steps, [EXAMPLE_STEPS[3]]);
  assert.deepEqual(trialPlan([forward, brake, {...wait, level: 'invalid'}]).steps, EXAMPLE_STEPS.slice(0, 3));
});

test('後退には停止確認の後のニュートラルが必要で、原因の行を表示できる', () => {
  const [forward, brake, wait, neutral, reverse] = rows();
  const initialNeutral = trialPlan([neutral, reverse]);
  assert.equal(initialNeutral.invalidIndex, 1);
  assert.match(initialNeutral.issue, /前進 → 制動 → 停止確認 → ニュートラル/);
  const missingNeutral = trialPlan([forward, brake, wait, reverse]);
  assert.equal(missingNeutral.invalidIndex, 3);
  assert.match(missingNeutral.issue, /直前にニュートラル/);
  const stoppedAfterNeutral = trialPlan([forward, brake, neutral, wait]);
  assert.equal(stoppedAfterNeutral.invalidIndex, 3);
  assert.match(stoppedAfterNeutral.issue, /制動の直後/);
  assert.match(trialPlan([brake]).issue, /制動の前に前進/);
  assert.deepEqual(trialPlan(rows()).states, [
    'forward', 'braking', 'stopped_braking', 'neutral_after_stop', 'reverse', 'neutral',
  ]);
  assert.equal(trialPlan([forward, brake, wait, neutral]).issue, '');
  assert.equal(trialPlan([forward, brake, wait, neutral, neutral, reverse, reverse]).issue, '');
});

test('未入力、有限範囲外、空・過剰な手順を確定しない', () => {
  const [row] = rows();
  for (const field of [{duration: ''}, {duration: '.019'}, {duration: '301'}, {level: 'NaN'}, {level: ''}, {level: '0'}, {level: '.001'}, {level: '1.01'}]) {
    assert.ok(trialPlan([{...row, ...field}]).issue);
  }
  assert.ok(trialPlan([]).issue);
  assert.ok(trialPlan(Array(129).fill(row)).issue);
  assert.equal(trialPlan([{...row, level: '1', duration: '0.02'}]).issue, '');
});

test('校正点の進行には端点設定と新しい一致報告と未確認の段階が必要', () => {
  assert.deepEqual(highPoints([1000,2000]).map(p => p.pwm), [1500, 1000, 2000, 1500]);
  assert.deepEqual(highPoints([1110,1921]).map(p => p.pwm), [1500, 1110, 1921, 1500]);
  const trial = {calibration:'tble-04sr', step_index:1, status:'running', pwm_us:1110, throttle:1,
    esc_limits_us:[1110,1921], requested_pwm_us:1110, pwm_observed:true, feedback_stale:false};
  assert.equal(canConfirmPoint(trial), true);
  for (const patch of [{confirmed_point:1}, {status:'cancel_requested'}, {pwm_us:1500}, {pwm_observed:false},
    {feedback_stale:true}, {calibration:undefined}, {step_index:2}, {step_index:3}, {step_index:null},
    {throttle:-1}, {requested_pwm_us:1000,pwm_us:1000}, {esc_limits_us:[1000,2000]}])
    assert.equal(canConfirmPoint({...trial, ...patch}), false);
  const neutral = {...trial, throttle:0, step_index:0, requested_pwm_us:1500, pwm_us:1500};
  assert.equal(canConfirmPoint(neutral), true);
  assert.equal(canConfirmPoint({...neutral,step_index:3}), false);
  assert.equal(canConfirmPoint({...trial,step_index:2,throttle:-1,pwm_us:1921,requested_pwm_us:1921}), true);
  for (const limits of [undefined,null,[],[1000],[1500,2000],[1000,1500],[999,2000],[1000,2001],
    [1200,1700.1],[1000,'2000'],[1000,2000,1500]]) {
    assert.equal(escLimits(limits), null);
    assert.equal(canConfirmPoint({...neutral,esc_limits_us:limits}), false);
    assert.equal(canConfirmPoint({...trial,esc_limits_us:limits}), false);
    assert.deepEqual(highPoints(limits).map(p => p.pwm),[1500,null,null,1500]);
  }
});
test('通常試験は前進端と制動端の異なる幅で算出し、停止確認中は直前の制動を維持する', () => {
  assert.deepEqual(stepPwms(EXAMPLE_STEPS, null), Array(6).fill(null));
  assert.deepEqual(stepPwms(EXAMPLE_STEPS, [1110,1921]), [1442,1563,1563,1500,1550,1500]);
  for (const value of [null, undefined, NaN, Infinity, 1.0001, -1.0001]) assert.equal(trialPwm(value, [1000,2000]), null);
  assert.equal(trialPwm(.1025, [1100,1900]), 1460); // Python round(102.5) = 102
  assert.equal(trialPwm(-.1035, [1100,1900]), 1541);
  assert.equal(trialPwm(-.1025, [1100,1900]), 1540);
  assert.equal(trialPwm(.1035, [1100,1900]), 1459);
  const match = {throttle:-.15, esc_limits_us:[1110,1921], requested_pwm_us:1563,
    pwm_us:1563, pwm_observed:true, feedback_stale:false};
  assert.equal(pwmMatches(match),true);
  assert.equal(pwmMatches({...match,requested_pwm_us:1575,pwm_us:1575}),false);
  assert.equal(pwmMatches({...match,esc_limits_us:null}),false);
});
