import assert from 'node:assert/strict';
import test from 'node:test';
import { formatJobDuration, historyBoundary, jobDurationSeconds, jobStageTimings } from '../src/job_status.ts';

test('local start and inclusive end minute cover every start within the specified minute', () => {
  const start = new Date(2026, 10, 21, 13, 42).getTime() / 1000;
  assert.equal(historyBoundary('2026-11-21', '13:42', false), start);
  assert.equal(historyBoundary('2026-11-21', '13:42', true), start + 60);
});

test('whole local day and open ranges cover the intended endpoints', () => {
  assert.equal(historyBoundary('2026-03-08', '', false), new Date(2026, 2, 8).getTime() / 1000);
  assert.equal(historyBoundary('2026-03-08', '', true), new Date(2026, 2, 9).getTime() / 1000);
  assert.equal(historyBoundary('', '', false), -Infinity);
  assert.equal(historyBoundary('', '', true), Infinity);
});

test('所要時間は保存値を優先し、旧ジョブの開始・終了時刻でも表示できる', () => {
  const finished = { status: 'succeeded', started: 1000, finished: 1061 };
  assert.equal(jobDurationSeconds(finished), 61);
  assert.equal(jobDurationSeconds({ ...finished, elapsed_seconds: 0 }), 0);
  assert.equal(jobDurationSeconds({ ...finished, elapsed_seconds: 62.8 }), 62.8);
  assert.equal(jobDurationSeconds({ ...finished, status: 'interrupted' }), null);
  assert.equal(jobDurationSeconds({ ...finished, status: 'interrupted', elapsed_seconds: 17 }), 17);
  for (const value of [null, undefined, 999, '1061', Infinity]) {
    assert.equal(jobDurationSeconds({ ...finished, finished: value }), null);
  }
});

test('工程の順序を保ち、計測値のない工程を所要時間に含めない', () => {
  const timings = [{ label: 'bag から画像を抽出', seconds: 23.2 }, { label: '連続 VO', seconds: 70.8 }];
  assert.deepEqual(jobStageTimings([timings[0], null, { label: ' ', seconds: 1 }, timings[1],
    { label: '失敗', seconds: NaN }, { label: '無効', seconds: -1 }]), timings);
  assert.deepEqual(jobStageTimings(undefined), []);
  assert.equal(formatJobDuration(0), '0.0 秒');
  assert.equal(formatJobDuration(21.23), '21.2 秒');
  assert.equal(formatJobDuration(59.96), '1 分 00 秒');
  assert.equal(formatJobDuration(3723.4), '1 時間 02 分 03 秒');
});
