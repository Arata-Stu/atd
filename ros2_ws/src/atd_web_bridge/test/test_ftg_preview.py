import json

from pytest import approx

from atd_web_bridge.ftg_preview import live_preview, observation


def test_preview_preserves_base_frame_cells_and_expires_stale_geometry():
    point = [.75, .3]
    payload = dict(stamp_ns=51_000_000_000, frame='base_link', state='tracking_gap',
                   input_speed_mps=.4, target_speed_mps=.5, steering_rad=.2, clearance_m=1.,
                   trajectory=[point], center_target=point, occupied='8101' + '00' * 100)
    sample = dict(observation(json.dumps(payload), 'writer'), age_s=.1, stale=False)
    preview = live_preview(sample, 'writer', 51.2)
    assert preview['frame'] == 'base_link'
    assert preview['occupied'] == [0, 7, 8]
    assert preview['trajectory'] == [[.75, .3]]
    assert preview['center_target'] == [.75, .3]
    assert preview['remaining_s'] == approx(.6)
    assert live_preview(sample, 'other', 51.2) is None
    assert live_preview(sample, 'writer', 52.) is None
    assert live_preview(sample, 'writer', 50.9) is None
    assert live_preview(dict(sample, age_s=1.), 'writer', 51.2) is None
    assert observation(json.dumps(dict(payload, trajectory=[[float('nan'), .3]])), 'writer') is None
    assert observation(json.dumps(dict(payload, occupied='GG' * 102)), 'writer') is None


def test_zero_command_matched_across_recovery_and_expiry():
    from atd_web_bridge.ftg_preview import FtgEvents
    events = FtgEvents()
    stamp = 1_797_183_319_060_373_087
    detail = dict(issue='', required_m=.04, passed=0, rejected=[['missing', .4, .1, .15]] * 21)
    packet = dict(stamp_ns=stamp, state='blocked', target_speed_mps=0, diagnostics=detail)
    good = dict(packet, state='tracking_gap', target_speed_mps=.759)
    events.decision(json.dumps(dict(good, stamp_ns=stamp-50_000_000)), 'plan')
    events.decision(json.dumps(packet), 'plan')
    events.decision(json.dumps(dict(good, stamp_ns=stamp+50_000_000)), 'plan')
    status = dict(message='操作権待ち', stamp_ns=stamp+200_000_000, stop_ns=stamp+2_000_000,
                  stop_reason='目標ゼロ', zero_plan_ns=stamp)
    sample = dict(events.drive(json.dumps(status), 'drive'), age_s=0, stale=False)
    now = stamp * 1e-9 + .3
    view = events.snapshot('plan', 'drive', sample, now)
    assert view['drive']['decision'] == view['loss']
    assert view['loss']['diagnostics'] == detail
    assert events.snapshot('other', 'drive', sample, now)['drive']['decision'] is None
    assert events.snapshot('plan', 'other', sample, now)['drive'] is None
    assert events.snapshot('plan', 'drive', sample, now+1)['drive'] is None
    # A delayed status with an adjacent ns must never be used for the stop.
    events.decision(json.dumps(dict(packet, stamp_ns=stamp+1)), 'plan')
    for i in range(50):
        events.decision(json.dumps(dict(packet, stamp_ns=stamp+2+i)), 'plan')
    assert events.snapshot('plan', 'drive', sample, now)['drive']['decision'] == view['loss']
    newer = dict(events.drive(json.dumps(dict(status, zero_plan_ns=stamp+100)), 'drive'), age_s=0, stale=False)
    assert events.snapshot('plan', 'drive', newer, now)['drive']['decision'] is None
    events.decision(json.dumps(dict(packet, stamp_ns=stamp+100)), 'plan')
    assert events.snapshot('plan', 'drive', newer, now)['drive']['decision']['diagnostics'] == detail


def test_diagnostic_input_and_invalid_points():
    from atd_web_bridge.ftg_preview import diagnostics
    waiting = dict(issue='TF 未取得', required_m=0, passed=0, rejected=[])
    assert diagnostics(dict(state='waiting_input', diagnostics=waiting)) == waiting
    for point in (['missing', .3, float('nan'), .5], ['unknown'], ['outside', 1], None):
        assert diagnostics(dict(state='blocked', diagnostics=dict(waiting, rejected=[point]*21))) is None


def test_optional_depth_keeps_the_exact_frame_and_rejects_bad_geometry():
    depth = dict(width=128, height=96, step=5, stamp_ns=1234567890, mm='01f4'*12288,
                 origin=[.2, 0, .12], axes=[[0,-1,0],[0,0,-1],[1,0,0]], intrinsics=[70,70,64,48],
                 rear_axle_m=.036, body_m=.17)
    packet = dict(stamp_ns=depth['stamp_ns'], state='blocked', frame='base_link', input_speed_mps=0,
                  target_speed_mps=0, steering_rad=0, clearance_m=0, occupied='00'*102, trajectory=[])
    def sample(d):
        return observation(json.dumps(dict(packet, depth=d)), 'writer')
    assert not observation(json.dumps(packet), 'writer')['depth_enabled']
    assert sample(depth)['depth']['mm']==depth['mm']
    assert sample(dict(depth, stamp_ns=depth['stamp_ns']-1))['depth'] is None
    for invalid in (dict(mm='0'), dict(width=129), dict(axes=[]), dict(intrinsics=[0,0,0,0])):
        assert sample(dict(depth, **invalid))['depth'] is None
    packet.update(scan_mm=[0]*180+[375]+[0]*180)
    assert sample(depth)['depth']['scan_mm'][180] == 375
    packet.update(scan_mm=[-1]*361)
    assert 'scan_mm' not in sample(depth)['depth']
    packet.update(scan_mm=[0]*361, state='waiting_input', stamp_ns=depth['stamp_ns']+100000000)
    assert 'scan_mm' not in sample(depth)['depth']
    assert sample(depth)['depth'] is not None
    packet.update(stamp_ns=depth['stamp_ns']+151000000)
    assert sample(depth)['depth'] is None


def test_depth_filter_diagnostics_are_optional_and_bounded():
    from atd_web_bridge.ftg_preview import diagnostics
    plane = dict(height_m=.118, delta_m=-.005, forward=.01, left=-.002, rms_m=.002, support=.85)
    stats = dict(missing=3, recovered=1, foreground=1, valid3=20, valid5=60,
                 floor_removed=123, floor_added=4, floor=plane)
    detail = dict(issue='', required_m=.04, passed=21, rejected=[])

    def parse(value):
        return diagnostics(dict(state='tracking_gap', diagnostics=dict(detail, depth_filter=value)))

    assert parse(stats)['depth_filter'] == stats
    for bad in (dict(valid5=73), dict(valid3=-1), dict(recovered=3), dict(floor=dict(plane, rms_m=float('nan')))):
        assert parse(dict(stats, **bad)) == detail
    del stats['floor']
    assert parse(stats)['depth_filter'] == stats


def test_missing_probes_only_describe_rejected_arcs():
    from atd_web_bridge.ftg_preview import diagnostics
    stats = dict(missing=22, recovered=1, foreground=0, valid3=8, valid5=24,
                 floor_removed=0, floor_added=0)
    rows = [[i, 'empty', 1, 100+i, 220, 0, 0] for i in range(21)]

    def parse(probes):
        detail = dict(issue='', required_m=.04, passed=0, rejected=[['missing', .5, 0, .14]]*21,
                      depth_filter=dict(stats, missing_probes=probes))
        return diagnostics(dict(state='blocked', diagnostics=detail))['depth_filter']

    assert parse(rows)['missing_probes'] == rows
    for invalid in (rows[:-1], [rows[1]]+rows[1:], [None]+rows[1:],
                    [[0, 'empty', 1, 1, 2, 8, 25]]+rows[1:]):
        assert parse(invalid) == stats


def test_vertical_scan_diagnostics():
    from atd_web_bridge.ftg_preview import diagnostics
    vertical = dict(bands=4, supported=1, near=0, sparse=0, gaps=1, valid=102, samples=108)
    stats = dict(missing=1, recovered=0, foreground=0, valid3=6, valid5=22,
                 floor_removed=0, floor_added=0, vertical=vertical,
                 missing_probes=[[10, 'gap', 0, 320, 290, 6, 3]])
    detail = dict(issue='', required_m=.04, passed=20, rejected=[['missing', .5, 0, .05]], depth_filter=stats)
    assert diagnostics(dict(state='tracking_gap', diagnostics=detail)) == detail
    vertical.update(eye_m=.123, half_height_m=.020)
    assert diagnostics(dict(state='tracking_gap', diagnostics=detail)) == detail
    vertical['eye_m'] = float('nan')
    assert 'eye_m' not in diagnostics(dict(state='tracking_gap', diagnostics=detail))['depth_filter']['vertical']
    vertical['valid'] = 109
    stats['missing_probes'][0][-1] = 4
    parsed = diagnostics(dict(state='tracking_gap', diagnostics=detail))['depth_filter']
    assert 'vertical' not in parsed and 'missing_probes' not in parsed


def test_variable_candidates_and_same_frame_comparison():
    payload = dict(stamp_ns=1000, frame='base_link', state='tracking_gap', occupied='00'*102,
                   input_speed_mps=0., target_speed_mps=.25, clearance_m=1.24, steering_rad=0.,
                   body=[.19, .24, .106], tuning=[30, 55, 150, 41, 20], gap=[.5, -.14, .14],
                   trajectory=[[i*.02, 0] for i in range(1, 63)],
                   comparison=dict(tuning=[55, 55, 350, 21, 35], passed=0, speed=0., clearance=0., trajectory=[]),
                   diagnostics=dict(issue='', total=41, passed=41, rejected=[], required_m=.04))
    sample = observation(json.dumps(payload), 'writer')
    assert sample['comparison'] == payload['comparison'] and sample['gap'] == payload['gap']
    assert sample['diagnostics']['total'] == 41 and len(sample['trajectory']) == 62
    payload['comparison']['passed'] = 42
    payload['diagnostics']['total'] = 39
    sample = observation(json.dumps(payload), 'writer')
    assert 'comparison' not in sample and sample['diagnostics'] is None


def test_stationary_imu_is_optional_and_validated_with_its_depth():
    from atd_web_bridge.ftg_preview import depth_sample
    depth = dict(stamp_ns=100, width=1, height=1, step=1, mm='0100', intrinsics=[1, 1, 0, 0],
                 axes=[[0, -1, 0], [0, 0, -1], [1, 0, 0]], origin=[.2, 0, .14], rear_axle_m=.036, body_m=.16)
    plain = depth_sample(depth, 100)
    assert 'floor_imu' not in plain
    imu = dict(state='ok', up=[0, 0, 1], accel_samples=101, gyro_samples=201, rms=.05, peak=.01)
    assert depth_sample(dict(depth, floor_imu=imu), 100)['floor_imu'] == imu
    for invalid in (dict(up=[0, 0, -1]), dict(up=[0, 0, 2]), dict(accel_samples=1),
                    dict(rms=float('nan')), dict(peak=1.), dict(state='unknown')):
        assert depth_sample(dict(depth, floor_imu={**imu, **invalid}), 100) == plain
    assert depth_sample(dict(depth, floor_imu={'state': 'tf'}), 100)['floor_imu'] == {'state': 'tf'}
    assert depth_sample(dict(depth, floor_imu=imu), 200_000_000) is None
