"""車載の元時刻で判定するライブ監視のテスト。"""
import json

from atd_web_bridge.auto_drive import AutoDriveWindow, NS


START = 1_780_000_000 * NS
MS = 1_000_000


def packet(stamp, state='driving'):
    return dict(stamp_ns=stamp, state=state, reason='低速前進', session_id='run', map_id='circuit',
                line='custom', max_speed_mps=.5, active=state == 'driving', braking=state == 'braking',
                pico=dict(stamp_ns=stamp - 2 * MS, sequence=2, selector=1, active_path=2,
                          rx_mode_us=1900, serial='abc', servo_us=1489, esc_us=1451, fault_bits=0),
                command=dict(stamp_ns=stamp - MS, sequence=3, kind='drive', steering=-.02, throttle=.1,
                             servo_us=1490, esc_us=1450),
                speed=dict(stamp_ns=stamp - 3 * MS, target_mps=.5, estimated_mps=-.02, validity_s=.25,
                           tracking_session_id='loc', epoch=2), last_stop=None)


def test_original_times_units_and_expiry_survive_heartbeats_and_paused_wall_clock():
    window = AutoDriveWindow()
    data = dict(packet(START), max_speed_mps=10.)
    window.receive(data, 'gid', START, 0)
    frame = window.current('gid', START, 0)['current']
    assert frame['speed']['estimated_mps'] == -.02
    assert (frame['command']['throttle'], frame['command']['esc_us'], frame['board']['esc_us']) == (.1, 1450, 1451)
    assert frame['speed']['stamp_s'] < frame['board']['stamp_s'] < frame['command']['stamp_s'] < frame['stamp_s']
    data['stamp_ns'] += 100 * MS
    window.receive(data, 'gid', START + 100 * MS, 100 * MS)
    # wall time is frozen at 100 ms, but the same Pico report expires 148 ms into the run.
    at = lambda ms: window.current('gid', START + 100 * MS, ms * MS)['current']
    assert at(147)['source'] == 'autonomous'
    assert at(148)['board'] is None and at(148)['source'] == 'unknown'
    assert at(148)['command'] and at(149)['command'] is None
    assert at(246)['speed'] and at(247)['speed'] is None
    assert at(600) is None


def test_controller_limit_decisions_follow_the_original_speed_sample_and_run():
    window = AutoDriveWindow()
    data = dict(packet(START), max_speed_mps=4., launch_speed_cap_mps=10.)
    limit = dict(planned_mps=6., cap_mps=4., target_limited=True, forward_output_limited=False)
    data['speed'].update(target_mps=4., limit=limit)
    window.receive(data, 'driver', START, 0)
    frame = window.current('driver', START, 0)['current']
    assert frame['launch_speed_cap_mps'] == 10.
    assert frame['speed']['limit'] == limit

    # Reaching the target exactly and clipping the throttle are independent.
    stamp = START + 20 * MS
    data = dict(packet(stamp), max_speed_mps=4., launch_speed_cap_mps=10.)
    throttle = dict(limit, planned_mps=4., target_limited=False, forward_output_limited=True)
    data['speed'].update(target_mps=4., limit=throttle)
    window.receive(data, 'driver', stamp, 20 * MS)
    report = window.current('driver', stamp, 20 * MS)
    assert [frame['speed']['limit'] for frame in report['history']] == [limit, throttle]
    assert report['current']['speed']['limit'] == throttle
    data['stamp_ns'] += 240 * MS
    window.receive(data, 'driver', data['stamp_ns'], 260 * MS)
    report = window.current('driver', data['stamp_ns'] + 7 * MS, 267 * MS)
    assert report['current'] and report['current']['speed'] is None

    other = dict(packet(START + 300 * MS), session_id='new-run')
    window.receive(other, 'driver', other['stamp_ns'], 300 * MS)
    report = window.current('driver', other['stamp_ns'], 300 * MS)
    assert len(report['history']) == 1 and report['current']['launch_speed_cap_mps'] is None
    assert 'limit' not in report['current']['speed']
    window.receive(data, 'driver', other['stamp_ns'], 300 * MS)
    assert window.current('driver', other['stamp_ns'], 300 * MS) == report


def test_missing_invalid_or_mismatched_limit_readings_keep_speed_but_do_not_invent_limit_status():
    window = AutoDriveWindow()
    valid = dict(planned_mps=.7, cap_mps=.5, target_limited=True, forward_output_limited=True)
    for i, patch in enumerate([dict(cap_mps=.6), dict(target_limited=False), dict(planned_mps=.4),
                               dict(planned_mps=float('inf')), dict(forward_output_limited=1), None]):
        stamp = START + i * MS
        data = dict(packet(stamp), launch_speed_cap_mps=.4)
        if patch is not None:
            data['speed']['limit'] = valid | patch
        window.receive(data, 'driver', stamp, i * MS)
        report = window.current('driver', stamp, i * MS)['current']
        assert report['speed']['target_mps'] == .5 and 'limit' not in report['speed']
        assert report['launch_speed_cap_mps'] is None


def test_overspeed_stop_requires_recorded_cause_and_original_launch_ceiling():
    window = AutoDriveWindow()
    recorded = dict(estimated_mps=1.02, cap_mps=1.)
    for i, cause in enumerate([None, dict(recorded, estimated_mps=1.), dict(recorded, cap_mps=.5), recorded]):
        stamp = START + i * MS
        data = dict(packet(stamp, 'latched_stop'), launch_speed_cap_mps=1.)
        data['last_stop'] = dict(stamp_ns=stamp, reason='推定速度が低速前進の許可範囲外です', overspeed=cause)
        window.receive(data, 'driver', stamp, i * MS)
        result = window.current('driver', stamp, i * MS)['last_stop']
        assert result['reason'] == data['last_stop']['reason']
        assert result.get('overspeed') == (recorded if cause == recorded else None)
    data = dict(packet(stamp + MS, 'propo'), launch_speed_cap_mps=1.)
    window.receive(data, 'driver', stamp + MS, 4 * MS)
    assert window.current('driver', stamp + MS, 4 * MS)['last_stop']['overspeed'] == recorded
    assert window.current(None, stamp + MS, 4 * MS, 0)['last_stop'] is None


def test_ch3_handoff_standby_drive_brake_fault_and_short_latch_between_polls():
    window = AutoDriveWindow()
    rows = [('propo', 1900, 0, 1, 0, 'jetson', 'propo'), ('arming', 1550, 1, 0, 0, 'middle', 'standby'),
            ('arming', 1900, 1, 2, 0, 'jetson', 'host'), ('driving', 1900, 1, 2, 0, 'jetson', 'autonomous'),
            ('braking', 1900, 1, 2, 0, 'jetson', 'autonomous'), ('latched_stop', 0, 0, 3, 1, 'unknown', 'fault'),
            ('propo', 1100, 0, 1, 0, 'propo', 'propo')]
    stop = dict(stamp_ns=START + 4 * 20 * MS, reason='自己位置の追跡を失いました')
    for i, (state, pulse, selector, path, faults, ch3, source) in enumerate(rows):
        stamp = START + i * 20 * MS
        data = packet(stamp, state)
        data['pico'].update(rx_mode_us=pulse, selector=selector, active_path=path, fault_bits=faults)
        if state in ('latched_stop', 'braking'):
            data['last_stop'] = stop
        if state == 'braking':
            data['command'].update(kind='brake', steering=0., throttle=-.4, servo_us=1500, esc_us=1700)
        elif state == 'latched_stop':
            data['command'].update(kind='disable', steering=0., throttle=0., servo_us=None, esc_us=None)
        window.receive(data, 'driver', stamp, stamp - START)
    report = window.current('driver', stamp + MS, stamp - START + MS)
    assert [(r['state'], r['board']['ch3'], r['source']) for r in report['history']] == [
        (state, ch3, source) for state, _, _, _, _, ch3, source in rows]
    assert report['history'][4]['command']['throttle'] == -.4
    assert report['history'][5]['board']['pwm_enabled'] is False
    assert report['history'][5]['board']['esc_us'] is None and report['history'][5]['command']['esc_us'] is None
    assert report['current']['source'] == 'propo'
    assert report['last_stop'] == {'reason': stop['reason'], 'stamp_s': stop['stamp_ns']/NS}


def test_reject_bad_or_stale_fields_independently():
    window = AutoDriveWindow()
    data = packet(START)
    data['pico']['stamp_ns'] -= 150 * MS
    data['command']['throttle'] = float('nan')
    data['speed']['target_mps'] = .75  # Preserve the observed cause of an over-limit stop.
    window.receive(data, 'gid', START, 0)
    frame = window.current('gid', START, 0)['current']
    assert frame['command'] is None and frame['source'] == 'unknown' and frame['speed']['target_mps'] == .75
    data = packet(START + MS)
    data['speed']['stamp_ns'] = START + 2 * MS
    window.receive(data, 'gid', START + MS, MS)
    frame = window.current('gid', START + MS, MS)['current']
    assert frame['speed'] is None and frame['command'] and frame['board']
    data = packet(START + 2 * MS)
    data['command']['stamp_ns'] -= 140 * MS
    window.receive(data, 'gid', START + 2 * MS, 2 * MS)
    frame = window.current('gid', START + 12 * MS, 12 * MS)['current']
    assert frame['source'] == 'host' and frame['board']['ch3'] == 'jetson' and frame['command'] is None


def test_dualsense_manual_output_is_distinct_from_autonomous_and_requires_fresh_command():
    window = AutoDriveWindow()
    data = packet(START, 'joy_manual')
    data['command'].update(kind='manual', throttle=-.3, esc_us=1650)
    window.receive(data, 'gid', START, 0)
    frame = window.current('gid', START, 0)['current']
    assert frame['source'] == 'joy' and frame['command']['throttle'] == -.3
    data = packet(START + 100 * MS, 'joy_manual')
    window.receive(data, 'gid', START + 100 * MS, 100 * MS)
    assert window.current('gid', START + 100 * MS, 100 * MS)['current']['source'] == 'host'


def test_publisher_session_clock_and_history_boundaries():
    window = AutoDriveWindow()
    for i in range(800):
        stamp = START + i * 20 * MS
        data = dict(packet(stamp), launch_speed_cap_mps=10.)
        data['speed']['limit'] = dict(planned_mps=.7, cap_mps=.5, target_limited=True, forward_output_limited=True)
        window.receive(data, 'gid', stamp, stamp - START)
    report = window.current('gid', stamp, stamp - START)
    assert len(report['history']) == 751
    assert len(json.dumps(report, ensure_ascii=False).encode()) < 1024 * 1024
    older = packet(stamp - MS)
    window.receive(older, 'gid', stamp, stamp - START)
    assert window.current('gid', stamp, stamp - START)['history'] == report['history']
    other = dict(packet(stamp), session_id='next')
    window.receive(other, 'gid', stamp, stamp - START)
    assert len(window.current('gid', stamp, stamp - START)['history']) == 1
    assert not window.current(None, stamp, stamp - START, 2)['history']
    assert not window.current('gid', stamp, stamp - START)['current']
    window.receive(other, 'new', stamp, stamp - START)
    assert not window.current('new', stamp - MS, stamp - START)['history']
