import assert from 'node:assert/strict';
import test from 'node:test';
import {breakdown, explain} from '../src/ftg_diagnostics.ts';

test('FTG displays distinct input, occlusion and depth causes', () => {
  assert.match(explain(null), /未受信/);
  assert.equal(explain({issue:'車速未受信'}),'車速未受信');
  const d = {issue:'', passed:0, required_m:.04, rejected:[
    ['occluded',.4,0,.05], ...Array(20).fill(['missing',.4,0,.05])]};
  assert.deepEqual(breakdown(d).map(r => [r.key,r.count]), [['missing',20],['occluded',1]]);
  assert.match(explain(d), /Depth 欠測 20.*奥行き不足 1/);
  assert.match(explain({...d, passed:3}), /3 \/ 21/);
});
