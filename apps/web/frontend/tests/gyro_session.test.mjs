import assert from 'node:assert/strict';
import test from 'node:test';
import {biasOption, observe, usableWindows} from '../src/gyro_session.ts';

const stamp = (offset, session='A') => ({session, latest_ns:String(1797408037566373535n + BigInt(offset))});
const waiting = {session:null, latest_ns:null};

test('Live counts gyro time in integer ns, ignoring stale polls and waiting for the first stamp', () => {
  assert.equal(observe(null, waiting), null);
  const a = observe(null, stamp(0));
  assert.deepEqual(observe(a, stamp(0)), a);
  const b = observe(a, stamp(4999999999));
  assert.ok(b.elapsed < 5);
  assert.equal(observe(b, stamp(5000000000)).elapsed, 5);
  assert.equal(b.first, a.first);
});

test('Changing sessions, dropout or decreasing stamps interrupt a Live measurement', () => {
  const start = observe(null, stamp(0));
  const current = observe(start, stamp(200000000));
  for (const status of [waiting, stamp(300000000,'B'), stamp(100000000)]) {
    assert.throws(() => observe(current, status), /計測し直し/);
  }
});

test('Invalid windows cannot be preselected or supply the 3DoF option', () => {
  assert.deepEqual(usableWindows([{index:0, issues:[]}, {index:1, issues:['欠測']}, {index:2, issues:[]}]), [0, 2]);
  assert.equal(biasOption({mean:[1,2,-0.00377809], issues:[]}), '--bias-rad-s=-0.00377809');
  assert.equal(biasOption({mean:[1,2,-0.0038836594501], issues:[]}), '--bias-rad-s=-0.003883659');
  assert.equal(biasOption({mean:[1,2,0], issues:[]}), '--bias-rad-s=0');
  assert.equal(biasOption({mean:[1,2,NaN], issues:[]}), '');
  assert.equal(biasOption({mean:[1,2,1], issues:['移動中']}), '');
});

test('XYZ copies signed body biases together with the 6DoF mode', () => {
  assert.equal(biasOption({mean:[-.00102,.00167,-.0037], issues:[]}, true),
    '--dof 6 --gyro-axes xyz --bias-x-rad-s=-0.00102 --bias-y-rad-s=0.00167 --bias-rad-s=-0.0037');
  assert.equal(biasOption({mean:[NaN,0,0], issues:[]}, true), '');
});
