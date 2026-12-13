import assert from 'node:assert/strict';
import test from 'node:test';
import {analyse, estimateFloor, project, scan, unproject} from '../src/ftg_depth.ts';

const depth={stamp_s:1,step:5,width:128,height:96,origin:[.2,0,.14],body_m:.16,
  rear_axle_m:.036,axes:[[0,-1,0],[0,0,-1],[1,0,0]],intrinsics:[74,74,63.5,47.5]};
function plane(offset,forward,left) {
  const [fx,fy,cx,cy]=depth.intrinsics;
  let mm='';
  for(let j=0;j<depth.height;j++)for(let i=0;i<depth.width;i++){
    const d=(depth.origin[2]-offset)/(forward+(j-cy)/fy-left*(i-cx)/fx);
    const z=(i%13===0||j%9===0)?0:i%7===0?690:0<d&&d<=4?Math.round(d*1000):0;
    mm+=z.toString(16).padStart(4,'0');
  }
  return {...depth,mm};
}
test('height sign, transverse and forward floor slopes with holes and outliers',()=>{
  for(const [offset,a,b] of [[.018,.02,-.012],[-.015,-.013,.02],[0,0,0]]){
    const d=plane(offset,a,b),{floor,missing,points}=analyse(d);
    assert.ok(floor);
    assert.ok(Math.abs(floor.offset-offset)<.002);
    assert.ok(Math.abs(floor.forward-a)<.002);
    assert.ok(Math.abs(floor.left-b)<.002);
    assert.ok(missing>.1 && missing<1);
    for(const {p,index} of points.slice(0,100)){
      const [u,v]=project(d,p);
      assert.ok(Math.abs(u-index%128)<1e-7 && Math.abs(v-Math.floor(index/128))<1e-7);
    }
  }
});
test('withhold estimates on missing data and strips, scan excludes floor and uses nearest return',()=>{
  assert.equal(unproject({...depth,mm:'0000'.repeat(128*96)}).length,0);
  assert.equal(estimateFloor(Array.from({length:100},(_,i)=>({p:[.3+i*.015,0,.01]})),depth.origin),null);
  const hits=scan([[.5,0,.01],[.6,0,.05],[1.2,0,.05],[.28,0,.4],[.9,.5,.05]].map(p=>({p})),depth.origin,.012,.2);
  assert.deepEqual(hits.map(x=>x.p),[[.6,0,.05],[.9,.5,.05]]);
});

test('show planner half-degree bins including an empty scan, with camera offset',()=>{
  const d=plane(0,0,0);
  const scan_mm=Array(361).fill(0);
  assert.equal(analyse({...d,scan_mm}).returns.length,0);
  scan_mm[180]=325;
  scan_mm[270]=1000;
  const hits=analyse({...d,scan_mm}).returns;
  assert.equal(hits.length,2);
  assert.equal(hits[0].range,.325);
  assert.equal(hits[0].p[0],.525);
  assert.ok(Math.abs(hits[1].p[1]-Math.SQRT1_2)<1e-10);
});
