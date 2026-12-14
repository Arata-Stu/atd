import assert from 'node:assert/strict';
import test from 'node:test';
import {breakdown, explain, missingDetails} from '../src/ftg_diagnostics.ts';

test('FTG displays distinct input, occlusion and depth causes', () => {
  assert.match(explain(null), /未受信/);
  assert.equal(explain({issue:'車速未受信'}),'車速未受信');
  const d = {issue:'', passed:0, required_m:.04, rejected:[
    ['occluded',.4,0,.05], ...Array(20).fill(['missing',.4,0,.05])]};
  assert.deepEqual(breakdown(d).map(r => [r.key,r.count]), [['missing',20],['occluded',1]]);
  assert.match(explain(d), /Depth 欠測 20.*奥行き不足 1/);
  assert.match(explain({...d, passed:3}), /3 \/ 21/);
});

test('depth failures show actual rejected heights and original straight probe',()=>{
  assert.equal(missingDetails(undefined),null);
  const d=missingDetails([[1,'empty',0,120,300,0,0],[10,'adjacent',1,250,120,7,22],[11,'empty',0,380,290,0,0]]);
  assert.equal(d.upper,1);
  assert.equal(d.lower,2);
  assert.deepEqual(d.counts,[['5×5 全欠測',2],['隣接欠測',1]]);
  assert.match(d.straight,/上段.*隣接欠測.*250, 120.*7\/9.*22\/25/);
});

test('band rejection shows minimum column count and contiguous gap size',()=>{
  const d=missingDetails([[10,'gap',0,320,290,6,3]]);
  assert.match(d.straight,/下段.*高さ帯の連続欠測.*最小有効 6\/9.*最長欠測 3段/);
});

test('eye-level probe is labelled independently of the lower and upper bands',()=>{
  const d=missingDetails([[10,'coverage',0,320,240,4,3]],true);
  assert.match(d.straight,/目線.*観測不足/);
  assert.doesNotMatch(d.straight,/下段|上段/);
});

test('denser FTG sampling uses the correct count and straight candidate',()=>{
  assert.match(explain({issue:'',passed:7,total:41,rejected:[]}), /7 \/ 41/);
  const detail=missingDetails([[10,'empty',0,100,100,0,0],[20,'gap',0,320,290,6,3]],true,41);
  assert.match(detail.straight,/目線.*320, 290/);
});
