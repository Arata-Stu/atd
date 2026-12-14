import assert from 'node:assert/strict';
import test from 'node:test';
import { appendFrame, chartSamples, exceedance, format, metricKey, pipelineOutputs, reception } from '../src/monitoring.ts';

const metric = {pid: 3, topic: '/infra', node: '/ftg', name: 'depth', kind: 'receive',
  age_ms: {count: 4, p99: 2.5}};
const frame = (index, metrics = [metric]) => ({index, session: 'test', time_ms: 100000 + index * 1000, metrics});

test('閾値超過率は有効件数が分母。超過なし・低頻度の超過・未計測を区別する', () => {
  assert.equal(exceedance({count: 90, exceeded: 3}), '3/90 (3.33%)');
  assert.equal(exceedance({count: 90, exceeded: 0}), '0/90 (0.00%)');
  assert.equal(exceedance({count: 12000, exceeded: 1}), '1/12000 (<0.01%)');
  for (const v of [undefined, {count: 90}, {count: 0, exceeded: 0}, {count: 3, exceeded: 4}]) {
    assert.equal(exceedance(v), '—');
  }
});

test('経路を実受信件数で分類し、未受信を DDS 扱いしない', () => {
  assert.equal(reception({...metric, ipc: 90, dds: 0}), 'rclcpp IPC');
  assert.equal(reception({...metric, ipc: 2, dds: 3}), 'IPC + DDS');
  assert.equal(reception({...metric, ipc: 0, dds: 2}), 'DDS');
  assert.equal(reception({...metric, ipc: 0, dds: 0}), '不明');
  assert.equal(reception({...metric, kind: 'output'}), '—');
});

test('元の時刻が有効な出力だけを抽出し、ゼロと欠測を分ける', () => {
  const first = {...metric, kind: 'publish', age_ms: {count: 3, p99: 0}};
  const second = {...metric, kind: 'output'};
  assert.deepEqual(pipelineOutputs([first, metric, {...first, age_ms: null}, second,
    {...second, age_ms: {count: 0}}]), [first, second]);
  for (const value of [null, undefined, NaN, Infinity]) assert.equal(format(value), '—');
  assert.equal(format(0), '0.00');
  assert.equal(format(.0001), '<0.01');
});

test('計測履歴は重複を除き最大 60 件。別起動・巻き戻し・時刻逆行でリセットする', () => {
  const history = Array.from({length: 90}, (_, i) => frame(i)).reduce(appendFrame, []);
  assert.equal(history.length, 60);
  assert.equal(history[0].index, 30);
  assert.equal(appendFrame(history, frame(89)).length, 60);
  for (const next of [frame(0), {...frame(90), session: 'next'}, {...frame(90), time_ms: 500}]) {
    assert.deepEqual(appendFrame(history, next), [next]);
  }
});

test('時系列は計測プロセスを区別し、古い時点の除外・欠測・正当なゼロを保持する', () => {
  const history = [frame(0), frame(100), frame(101, [{...metric, pid: 9}]), frame(102, []),
    frame(104, [{...metric, age_ms: {count: 1, p99: 0}}])];
  assert.deepEqual(chartSamples(history, metricKey(metric), 'age_ms'), [
    {index: 100, seconds: -4, value: 2.5, continuous: false}, {index: 101, seconds: -3, value: null, continuous: true},
    {index: 102, seconds: -2, value: null, continuous: true}, {index: 104, seconds: 0, value: 0, continuous: false},
  ]);
});

test('同じ集計の重複を除外し、欠番・時刻逆行をまたいで配信遅延を補間しない', () => {
  const history = [2, 3, 3, 4, 6, 7].map((seq, index) => frame(index, [
    {...metric, seq, steady_ns: index === 5 ? 1 : seq * 1000, delivery_ms: {count: 2, p99: seq}},
  ]));
  const samples = chartSamples(history, metricKey(metric), 'delivery_ms');
  assert.deepEqual(samples.map(p => p.value), [2, 3, 4, 6, 7]);
  assert.deepEqual(samples.map(p => p.continuous), [false, true, false, false, false]);
});
