import test from 'node:test';
import assert from 'node:assert/strict';
import {draftStep, EXAMPLE_STEPS, stepCommand, trialPlan} from '../src/esc_trial.ts';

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
