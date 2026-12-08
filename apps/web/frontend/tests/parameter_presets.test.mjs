import assert from 'node:assert/strict';
import test from 'node:test';
import { parameterText, presetGroups, presetValues, sameParameters } from '../src/parameter_presets.ts';

test('preset groups cover the eight dynamically adjustable driving parameters', () => {
  assert.deepEqual(presetGroups.map(group => group.names.length), [3, 3, 2]);
  assert.equal(new Set(presetGroups.flatMap(group => group.names)).size, 8);
});

test('only selected values are sent, with numbers, booleans and literal strings intact', () => {
  const rows = [{name: 'gain', value: 0.4, type: 3}, {name: 'enabled', value: true},
    {name: 'mode', value: ''}, {name: 'counts', value: [1, 2], type: 7}];
  const drafts = {gain: '.5', enabled: 'false', mode: '001', counts: '[2,3]', hidden: '8'};
  assert.deepEqual(presetValues(rows, drafts), {
    values: {gain: 0.5, enabled: false, mode: '001', counts: [2, 3]}, error: '',
  });
  assert.deepEqual(presetValues(rows, {}).values.counts, [1, 2]);
  assert.equal(parameterText(false), 'false');
});

test('invalid entries keep an entire batch from being sent', () => {
  for (const [row, text] of [
    [{value: 3, type: 2}, '1.5'], [{value: 3, type: 2}, '9007199254740992'],
    [{value: 0}, '9007199254740993'], [{value: [0]}, '[9007199254740993]'],
    [{value: 0.3}, ''], [{value: 0.3}, 'Infinity'], [{value: true}, '1'],
    [{value: [0], type: 5}, '[256]'], [{value: [1], type: 7}, '[1.2]'],
    [{value: [], type: 6}, '[true,1]'], [{value: [], type: 9}, '[5]'],
    [{value: [1,2]}, '[1,null]'], [{value: []}, '[1,[2]]'],
  ]) {
    const result = presetValues([{name: 'first', value: 0}, {...row, name: 'invalid'}], {invalid: text});
    assert.match(result.error, /invalid/);
    assert.deepEqual(result.values, {});
  }
  assert.deepEqual(presetValues([{name: 'flags', value: [], type: 6}], {flags: '[]'}).values, {flags: []});
});

test('successful readback includes exactly the requested parameter names, types and values', () => {
  const expected = {zero: 0, a: [1, 2], b: 'yes'};
  assert.equal(sameParameters(expected, {a: [1, 2], b: 'yes', zero: 0}), true);
  for (const observed of [undefined, {a: [1, 2], b: 'yes'}, {...expected, zero: false}, {...expected, a: [2, 1]},
    {...expected, b: 'no'}, {...expected, other: 3}]) {
    assert.equal(sameParameters(expected, observed), false);
  }
});
