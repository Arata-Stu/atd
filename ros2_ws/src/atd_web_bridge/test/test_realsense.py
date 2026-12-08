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
