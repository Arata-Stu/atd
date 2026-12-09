import assert from 'node:assert/strict';
import test from 'node:test';
import { EMPTY_VELOCITY_HISTORY, updateVelocityHistory, velocitySegments } from '../src/live_velocity.ts';

const sample = (stamp, linear_mps, angular_rps = .4) => ({stamp, linear_mps, angular_rps, age_s: .01, stale: false});

test('velocity history preserves observed timestamps and duplicate polls do not create points', () => {
  let history = updateVelocityHistory(EMPTY_VELOCITY_HISTORY, sample(10, .6), 'ekf-a');
  assert.equal(updateVelocityHistory(history, sample(10, .6), 'ekf-a'), history);
  history = updateVelocityHistory(history, sample(10.25, .8, .5), 'ekf-a');
  assert.deepEqual(velocitySegments(history, 'linear_mps'), [[[10, .6], [10.25, .8]]]);
  assert.deepEqual(velocitySegments(history, 'angular_rps'), [[[10, .4], [10.25, .5]]]);
});

test('stale reports and an EKF stream reset break the curve without fabricating zero speed', () => {
  let history = updateVelocityHistory(EMPTY_VELOCITY_HISTORY, sample(10, .6), 'ekf-a');
  history = updateVelocityHistory(history, {...sample(10.25, .5), stale: true}, 'ekf-a');
  history = updateVelocityHistory(history, sample(10.5, .9), 'ekf-a');
  history = updateVelocityHistory(history, sample(10.75, .2), 'ekf-b');
  assert.deepEqual(velocitySegments(history, 'linear_mps'), [[[10, .6]], [[10.5, .9]], [[10.75, .2]]]);
});

test('a disconnected VSLAM stream does not modify the RPM history', () => {
  let vo = updateVelocityHistory(EMPTY_VELOCITY_HISTORY, sample(10, .6), 'vo-a');
  let rpm = updateVelocityHistory(EMPTY_VELOCITY_HISTORY, sample(10, .8), 'ekf-a');
  vo = updateVelocityHistory(vo);
  rpm = updateVelocityHistory(rpm, sample(10.25, .9), 'ekf-a');
  assert.deepEqual(velocitySegments(vo, 'linear_mps'), [[[10, .6]]]);
  assert.deepEqual(velocitySegments(rpm, 'linear_mps'), [[[10, .8], [10.25, .9]]]);
});
