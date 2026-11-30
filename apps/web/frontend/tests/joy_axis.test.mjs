import assert from 'node:assert/strict';
import test from 'node:test';
import { previewJoyAxis } from '../src/joy_axis.ts';

const stick = {code: 3, mode: 'bipolar', negative: -.8, center: .1, positive: .7, deadzone: .05};

test('stick preview follows the selected axis and the edited center and endpoints', () => {
  assert.equal(previewJoyAxis([1, 1, 1, .1], stick), 0);
  assert.equal(previewJoyAxis([0, 0, 0, -.8], stick), -1);
  assert.equal(previewJoyAxis([0, 0, 0, .7], stick), 1);
  assert.equal(previewJoyAxis([0, 0, 0, .12], stick), 0);
  assert.equal(previewJoyAxis([0, 0, 0, -.8], {...stick, negative: .7, positive: -.8}), 1);
});

test('preview handles unipolar triggers and leaves unavailable or invalid axes blank', () => {
  const trigger = {code: 0, mode: 'unipolar', negative: -1, center: -1, positive: 1, deadzone: 0};
  assert.equal(previewJoyAxis([-1], trigger), 0);
  assert.equal(previewJoyAxis([0], trigger), .5);
  assert.equal(previewJoyAxis([1], trigger), 1);
  assert.equal(previewJoyAxis([1], stick), undefined);
  assert.equal(previewJoyAxis([0, 0, 0, .1], {...stick, center: .7}), undefined);
});
