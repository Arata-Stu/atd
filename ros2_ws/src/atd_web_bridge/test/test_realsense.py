from types import SimpleNamespace as NS

from atd_web_bridge.realsense import ingress_sample


def report(seconds, left_frames, gyro_frames, *, missing=2, gpu_checks=0, gpu_mapped=0):
    def row(name, hz, frames, with_counter):
        values = dict(expected_fps=hz, callback_frames=frames,
                      device_counter_frames=frames if with_counter else 0,
                      missing_counter_slots=missing if with_counter else 0,
                      device_timestamp_frames=frames, device_timestamp_gaps=3,
                      gpu_pointer_checks=gpu_checks, gpu_mapped_frames=gpu_mapped)
        return NS(name='camera: ' + name + ' SDK ingress', level=0, hardware_id='123',
                  values=[NS(key=k, value=str(v)) for k, v in values.items()])
    return NS(header=NS(stamp=NS(sec=seconds, nanosec=0)), status=[
        NS(name='camera: Temperatures', values=[]),
        row('gyro', 400, gyro_frames, False), row('infra1', 90, left_frames, True)])


def test_rates_use_independent_sdk_callback_counts_and_keep_loss_evidence():
    first = ingress_sample(report(10, 90, 400), 'publisher', None)
    assert first['streams'][0]['received_hz'] is None
    actual = ingress_sample(report(12, 268, 1199, missing=4, gpu_checks=200, gpu_mapped=198),
                            'publisher', dict(first, stale=False))
    left, gyro = actual['streams']
    assert (left['stream'], left['received_hz'], left['missing_counter_slots']) == ('infra1', 89, 4)
    assert (left['gpu_pointer_checks'], left['gpu_mapped_frames']) == (200, 198)
    assert (gyro['received_hz'], gyro['device_counter_frames'], gyro['device_timestamp_gaps']) == (399.5, 0, 3)


def test_rate_rebases_on_resets_and_ignores_duplicate_diagnostics():
    first = dict(ingress_sample(report(10, 100, 450), 'publisher', None), stale=False)
    assert ingress_sample(report(10, 100, 450), 'publisher', first) is None
    assert ingress_sample(report(9, 180, 850), 'publisher', first) is None
    scenarios = [
        ('publisher', report(11, 12, 450), first),
        ('publisher', report(9, 180, 850), dict(first, stale=True)),
        ('replacement', report(11, 180, 850), first),
        ('publisher', report(11, 180, 850), dict(first, stale=True)),
    ]
    for gid, message, previous in scenarios:
        assert ingress_sample(message, gid, previous)['streams'][0]['received_hz'] is None


def test_startup_and_unrelated_diagnostics_are_ignored():
    unrelated = NS(name='camera: infra1 SDK ingress', values=[])
    other = NS(name='camera: temperature', values=[])
    message = NS(header=NS(stamp=NS(sec=10, nanosec=0)), status=[unrelated, other])
    assert ingress_sample(message, 'publisher', None) is None


def test_binary_diagnostic_levels_decode_as_octets():
    message = report(10, 90, 400)
    message.status[1].level = b'\x01'
    message.status[2].level = b'\x00'
    sample = ingress_sample(message, 'publisher', None)
    assert [(row['stream'], row['level']) for row in sample['streams']] == [('infra1', 0), ('gyro', 1)]

    message.status[2].level = b''
    assert [row['stream'] for row in ingress_sample(message, 'publisher', None)['streams']] == ['gyro']


def test_alternation_window_excludes_gaps_and_handles_restart():
    from atd_web_bridge.realsense import EMITTER_COUNTS, EVIDENCE

    def message(sec, **values):
        data = report(sec, sec * 90, sec * 400)
        depth = data.status[-1]
        depth.name = 'camera: depth SDK ingress'
        counts = dict.fromkeys(EMITTER_COUNTS + EVIDENCE, 0)
        counts.update(history='01-10?X', last=sec * 90)
        counts.update(values)
        depth.values.extend(NS(key='emitter_' + k, value=str(v)) for k, v in counts.items())
        return data

    first = dict(ingress_sample(message(1, depth=45), 'a', None), stale=False)
    assert first['streams'][-1]['emitter']['window'] is None
    second = message(3, on=90, off=89, stereo=88, depth=133, checks=178, repeats=1, gaps=1,
                     on_valid_sum=8, on_valid_samples=10, off_ir_sum=42, off_ir_samples=2)
    actual = ingress_sample(second, 'a', first)
    depth = actual['streams'][-1]
    assert (depth['received_hz'], depth['emitter']['history']) == (90, '01-10?X')
    window = depth['emitter']['window']
    assert (window['depth_hz'], window['stereo_hz'], window['repeats'], window['gaps']) == (44, 44, 1, 1)
    assert window['on_valid'] == .8 and window['off_ir'] == 21 and window['on_ir'] is None
    for msg, before in [(message(4), first), (second, dict(first, stale=True))]:
        assert ingress_sample(msg, 'a', before)['streams'][-1]['emitter']['window'] is None
    for bad in [dict(history='012'), dict(history='0' * 33), dict(on=-1), dict(repeats=2, checks=1)]:
        assert ingress_sample(message(3, **bad), 'a', first)['streams'][-1]['emitter'] is None
