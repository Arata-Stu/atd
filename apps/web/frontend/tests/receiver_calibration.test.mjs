import assert from 'node:assert/strict';
import test from 'node:test';
import {
  boardProfile, calibrationWriteIssue, legacyReceiver, parseReceiver, pwmComparison,
  receiverDefaults, receiverIssue, receiverPulse, sameReceiver, validCalibration,
} from '../src/receiver_calibration.ts';
import { propoPulseUs } from '../src/propo_profile.ts';

const settings = boardProfile([140, 1002, 1840, 154, 1006, 1860], 1516);
test('default receiver conversion preserves all 11-bit values on both axes', () => {
  for (let raw = 0; raw <= 2047; raw++) {
    for (const axis of ['steering', 'throttle'])
      assert.equal(receiverPulse(receiverDefaults, axis, raw), propoPulseUs(raw));
  }
});
test('neutral and full travel, with one steering correction', () => {
  assert.equal(receiverPulse(settings, 'steering', 1002), 1516);
  assert.equal(receiverPulse(settings, 'throttle', 1006), 1500);
  assert.equal(receiverPulse(settings, 'throttle', 580), 1250);
  assert.equal(receiverPulse(settings, 'steering', 2047), 2000);
  assert.deepEqual(pwmComparison(settings, 'steering', 1516),
    {raw:1002, pulse:1516, host:1516, normalized:.032, delta:0});
  assert.equal(pwmComparison(settings, 'steering', 1000).delta, 16);
  assert.equal(pwmComparison(receiverDefaults, 'throttle', 1457).normalized, .086);
});
test('every reachable PWM round-trips through both routes', () => {
  for (const profile of [settings, {...settings, throttle:[401,500,1100], servo_neutral_us:1485}]) {
    for (const axis of ['steering', 'throttle']) {
      const pulses = new Set(Array.from({length:2048}, (_, i) => receiverPulse(profile, axis, i)));
      for (let target=1000; target<=2000; target++) {
        const row = pwmComparison(profile, axis, target);
        assert.equal(row.host, target);
        assert.equal(row.delta === 0, pulses.has(target));
      }
    }
  }
});
test('invalid, missing and legacy calibration stay unconfirmed', () => {
  assert.equal(boardProfile(undefined, 1500), null);
  assert.equal(boardProfile([140,1002,1840,154,1006,1860], undefined), null);
  for (const value of [null, {}, {...settings, throttle:[999,999,1500]}, {...settings, steering:[-1,992,2048]},
      {...settings, servo_neutral_us:NaN}, {...settings, esc_us:1507}]) assert.ok(receiverIssue(value));
  assert.equal(pwmComparison(settings, 'steering', 999), null);
});

const asymmetric = {
  ...settings, steering: [133, 950, 1800], steering_deadband: 17,
  throttle: [202, 1015, 1878], throttle_deadband: 13,
  servo_min_us: 1140, servo_max_us: 1865, esc_min_us: 1107, esc_max_us: 1966,
};
test('v2 validates the Pico ranges including deadband edges and trim', () => {
  assert.equal(receiverIssue(asymmetric), '');
  assert.equal(receiverIssue({...asymmetric, steering_deadband:255, throttle_deadband:255}), '');
  for (const patch of [
    {steering_deadband:256}, {steering_deadband:1.5}, {throttle_deadband:-1},
    {steering:[933, 950, 1000]}, {throttle:[100, 1015, 1028]}, {servo_min_us:999},
    {servo_min_us:1500}, {servo_neutral_us:1140}, {servo_neutral_us:1865},
    {servo_max_us:2001}, {servo_min_us:1100.5}, {esc_min_us:1500}, {esc_max_us:1500},
    {esc_max_us:2001}, {esc_min_us:'1000'}, {esc_min_us:null}, {extra:123},
  ]) assert.ok(receiverIssue({...asymmetric, ...patch}), JSON.stringify(patch));
});
test('legacy settings use exact defaults, with no lossy export or malformed v2 fallback', () => {
  const legacy = legacyReceiver(settings);
  assert.equal(legacy.schema, 'atd.receiver.v1');
  assert.deepEqual(parseReceiver(JSON.stringify(legacy)), settings);
  assert.deepEqual(parseReceiver(JSON.stringify(asymmetric)), asymmetric);
  assert.equal(legacyReceiver(asymmetric), null);
  for (const value of [{...legacy, steering_deadband:1}, {...legacy, throttle:null},
      {...asymmetric, esc_min_us:undefined}, {...asymmetric, schema:'atd.receiver.v1'}, null])
    assert.throws(() => parseReceiver(JSON.stringify(value)));
  assert.ok(sameReceiver(asymmetric, Object.fromEntries(Object.entries(asymmetric).reverse())));
  for (const key of Object.keys(asymmetric)) {
    const value = Array.isArray(asymmetric[key]) ? [0, 1, 2] : 123;
    assert.equal(sameReceiver(asymmetric, {...asymmetric, [key]:value}), false);
  }
});
test('Rev6 applies neutral, inclusive raw deadband, asymmetric rounding and trim before clipping', () => {
  for (const [raw, us] of [[0,1140], [133,1140], [533,1266], [933,1516], [950,1516], [967,1516], [1800,1865], [2047,1865]])
    assert.equal(receiverPulse(asymmetric, 'steering', raw), us);
  for (const [raw, us] of [[0,1107], [202,1107], [602,1304], [1002,1500], [1015,1500], [1028,1500], [1453,1733], [1878,1966], [2047,1966]])
    assert.equal(receiverPulse(asymmetric, 'throttle', raw), us);
  assert.equal(pwmComparison(asymmetric, 'throttle', 1457).normalized, .110);
  assert.equal(pwmComparison(asymmetric, 'throttle', 1501).normalized, -.003);
  assert.equal(pwmComparison(asymmetric, 'throttle', 1966).normalized, -1);
  assert.equal(pwmComparison(asymmetric, 'throttle', 1107).normalized, 1);
  assert.equal(pwmComparison(asymmetric, 'throttle', 1106), null);
  assert.equal(pwmComparison(asymmetric, 'steering', 1866), null);
});
test('all v2 target pulses round-trip including low resolution inputs and limited steering travel', () => {
  for (const profile of [asymmetric, {...asymmetric, steering:[928,950,1030], throttle:[998,1015,1040]},
      {...asymmetric, servo_neutral_us:1141, servo_max_us:2000, esc_min_us:1499, esc_max_us:1501}]) {
    for (const axis of ['steering', 'throttle']) {
      const limits = axis === 'steering' ? [profile.servo_min_us, profile.servo_max_us] : [profile.esc_min_us, profile.esc_max_us];
      const pulses = new Set(Array.from({length:2048}, (_, i) => receiverPulse(profile, axis, i)));
      for (let target=limits[0]; target<=limits[1]; target++) {
        const row = pwmComparison(profile, axis, target);
        assert.equal(row.host, target);
        assert.equal(row.pulse, receiverPulse(profile, axis, row.raw));
        assert.equal(row.delta === 0, pulses.has(target));
      }
    }
  }
});
test('only a known, current board with BEC off and no active control path accepts setup', () => {
  const calibration = {profile:asymmetric, revision:1, generation:0, dirty:false};
  const board = {instance_id:'P1', serial:'1234', connected:true, streaming:true, stale:false, calibration,
    telemetry:{stale:false, rc_valid:false, power_ready:false, vbec_mv:999, active_path:3}};
  assert.equal(calibrationWriteIssue(board, 'jetson'), '');
  assert.equal(calibrationWriteIssue({...board, telemetry:{...board.telemetry, active_path:0}}, 'jetson'), '');
  assert.ok(calibrationWriteIssue(board, ''));
  for (const patch of [{stale:true}, {serial:''}, {instance_id:''}, {streaming:false}, {connected:false},
      {calibration:null}, {calibration:{...calibration, revision: -1}}, {telemetry:null}])
    assert.ok(calibrationWriteIssue({...board, ...patch}, 'jetson'));
  for (const patch of [{stale:true}, {power_ready:true}, {power_ready:0}, {vbec_mv:1000}, {vbec_mv:null},
      {vbec_mv:-1}, {active_path:1}, {active_path:2}, {active_path:undefined}])
    assert.ok(calibrationWriteIssue({...board, telemetry:{...board.telemetry,...patch}}, 'jetson'));
  for (const patch of [{dirty:null}, {revision:0x100000000}, {generation:1.5}, {profile:null}])
    assert.equal(validCalibration({...calibration, ...patch}), false);
});
