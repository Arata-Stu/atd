import test from 'node:test';
import assert from 'node:assert/strict';
import { measuredMinimum, minimumFromPwm, minimumToPwm } from '../src/throttle_minimum.ts';

test('実測と旧 YAML の既定値は発進・維持ともに 1484 µs', () => {
  assert.deepEqual(minimumToPwm(), measuredMinimum);
  assert.deepEqual(minimumFromPwm(measuredMinimum),
    {reference_forward_us: 1000, start_min: .032, sustain_min: .032});
  assert.equal(minimumFromPwm({...measuredMinimum, sustainUs: '1485'}).sustain_min, .030);
});

test('前進端が変わっても Rev6 の整数 PWM と往復できる', () => {
  for (const ref of [1000, 1100, 1143, 1400, 1499]) {
    for (let us = ref; us < 1500; ++us) {
      const inputs = {forwardUs: String(ref), startUs: String(us), sustainUs: '1499'};
      assert.deepEqual(minimumToPwm(minimumFromPwm(inputs)), inputs);
    }
  }
  for (const changes of [{forwardUs: '1485'}, {startUs: '1485'}, {sustainUs: '1500'}, {startUs: ''},
    {forwardUs: '999'}, {sustainUs: '1484.5'}]) {
    assert.equal(minimumFromPwm({...measuredMinimum, ...changes}), null);
  }
});
