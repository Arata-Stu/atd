import assert from 'node:assert/strict';
import test from 'node:test';
import { advanceTrace, receiverSamples, traceCsv, traceStats } from '../src/receiver_trace.ts';
import { propoDisplay, propoTelemetryFresh } from '../src/propo_profile.ts';

const sample = n => [1000000 + n * 10000, n, n + 10, 990 + n % 5, 1010 - n % 3];
const start = () => ({source:'A', fullRate:true, after:sample(0)[0], rows:[], done:false});

test('779 ms browser updates hold only the display and do not override invalid or expired data', () => {
  const state = {connected:true, board:{connected:true, streaming:true, instance_id:'p', stale:false,
    telemetry:{age_s: .052, stale:false, channels:Array(16).fill(990), rc_valid:true, sbus_fresh:true, sbus_flags:0}}};
  assert.equal(propoTelemetryFresh(state, 1000, 1779), false);
  assert.deepEqual(propoDisplay(state, 1000, 1779), {telemetry:true, rc:true});
  assert.equal(propoDisplay(state, 1000, 2201).telemetry, false);
  state.board.telemetry.sbus_flags = 8;
  assert.equal(propoDisplay(state, 1000, 1020).rc, false);
  state.board.telemetry.age_s = .4;
  assert.equal(propoDisplay(state, 1000, 1020).telemetry, false);
  state.board.telemetry.age_s = .02;
  state.board.streaming = false;
  assert.equal(propoDisplay(state, 1000, 1020).telemetry, false);
});

test('5 seconds use the board clock, retain both signals, deduplicate overlapping batches and freeze', () => {
  let t = start();
  for (let n=0; n<600; n+=40)
    t=advanceTrace(t,'A',Array.from({length:80},(_,i)=>sample(n+i)),true);
  assert.equal(t.done,true);
  assert.equal(t.rows.length,501);
  assert.deepEqual(t.rows[0],sample(1));
  assert.deepEqual(t.rows.at(-1),sample(501));
  assert.deepEqual(traceStats(t.rows,3),{min:990,max:994,range:4,median:992,center:992,band:2});
  assert.equal(traceStats(t.rows,4).range,2);
  assert.equal(traceStats([sample(0),sample(1)],3).median,990.5);
  assert.equal(traceStats([sample(0),sample(1)],3).center,991);
  const csv=traceCsv(t.rows).trim().split('\n');
  assert.equal(csv.length,502);
  assert.equal(csv[1],'0,1010000,1,11,991,1009');
  assert.ok(csv.at(-1).startsWith('5000000,'));
});

test('invalid input, source change, gap or clock reset abort without completing', () => {
  const t=advanceTrace(start(),'A',[sample(0),sample(1)],true);
  for(const [source,rows] of [['A',[]],['B',[sample(2)]],['A',[sample(3)]],['A',[sample(0)]]]){
    const next=advanceTrace(t,source,rows,true);
    assert.ok(next.error);
    assert.equal(next.done,false);
  }
  assert.deepEqual(receiverSamples(null,[sample(1)]),[]);
  assert.deepEqual(receiverSamples({},[[22,1,1,-1,992]]),[]);
});

test('legacy status sampling uses actual timestamps without filling missed points',()=>{
  let t={...start(),fullRate:false};
  for(let i=10;i<=510;i+=10){
    const [board_us,sequence,sbus_frames,...channels]=sample(i);
    t=advanceTrace(t,'A',receiverSamples({board_us,sequence,sbus_frames,channels}),false);
  }
  assert.equal(t.done,true);
  assert.equal(t.rows.length,51);
});
