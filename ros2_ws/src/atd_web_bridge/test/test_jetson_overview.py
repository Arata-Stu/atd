from types import SimpleNamespace as NS

from pytest import approx

from atd_web_bridge.jetson_overview import JetsonLoadWindow, load_sample, recent_joy, recent_recording


def diagnostic(path, *, message='', level=0, **fields):
    return NS(name=f'jetson_stats/{path}', level=level, message=message,
              values=[NS(key=key, value=value) for key, value in fields.items()])


def array(seconds, *status):
    return NS(header=NS(stamp=NS(sec=int(seconds), nanosec=round((seconds % 1) * 1e9))), status=status)


def test_jtop_reads_binary_ram_units_online_temperatures_and_total_power():
    sample = load_sample(array(100,
        diagnostic('cpu/0', Idle=' 60.00%'), diagnostic('cpu/1', Idle=' 80.00%'),
        diagnostic('cpu/2'), diagnostic('cpu/3', Idle='nan%'), diagnostic('cpu/4', Idle='110%'),
        diagnostic('gpu/ga10b', Used=' 0.00%'), diagnostic('gpu/other', Used='invalid%'),
        diagnostic('mem/ram', Use='768M', Total='7.4G'),
        diagnostic('temp/CPU', message=' 58.25C'), diagnostic('temp/GPU', message='87.25C more than 84.00C', level=1),
        diagnostic('temp/stale-int', message='120.0C', level=3),
        diagnostic('temp/stale-byte', message='121.0C', level=b'\x03'),
        diagnostic('temp/offline', message='Offline'),
        diagnostic('power/VDD_IN', Power='825mW', Average='500mW'),
        diagnostic('power/VDD_CPU', Power='5.4W')))
    assert sample == dict(stamp_s=100., cpu_percent=30., gpu_percent=0., ram_used_gib=.75,
                          ram_total_gib=7.4, temperature_c=87.25, temperature_sensor='GPU', power_w=approx(.825))


def test_jtop_neither_invents_total_from_partial_rails_nor_treats_empty_power_as_zero():
    assert load_sample(array(100, diagnostic('power/VDD_CPU', Power='5.4W')))['power_w'] is None
    assert load_sample(array(100, diagnostic('power/ALL', Power='0.0mW')))['power_w'] is None
    assert load_sample(array(100, diagnostic('power/ALL', Power='12.1W')))['power_w'] == 12.1
    assert load_sample(array(100, diagnostic('power/POM_5V_IN', Power='13.2W')))['power_w'] == 13.2


def test_window_retains_spikes_between_browser_polls_and_expires_current_values():
    window = JetsonLoadWindow(2.5)
    for stamp, load in [(100., 10), (100.5, 97), (101., 12), (101., 15)]:
        window.receive(array(stamp, diagnostic('gpu/ga10b', Used=f'{load}%')), 'writer', stamp - 90)
    current = window.snapshot('writer', 101.1, 11.1)
    assert current['window_s'] == 60 and current['gpu_percent'] == 12
    assert [sample['gpu_percent'] for sample in current['history']] == [10, 97, 12]
    stale = window.snapshot('writer', 103.6, 13.6)
    assert stale['gpu_percent'] is None and stale['remaining_s'] == 0
    assert [sample['gpu_percent'] for sample in stale['history']] == [10, 97, 12]
    assert window.snapshot('old-writer', 101.1, 11.1) is None
    window.receive(array(110.), 'writer', 20.)
    assert window.snapshot('writer', 110., 20.)['history'][-1]['gpu_percent'] is None
    assert window.snapshot('writer', 171., 81.) is None
    window.receive(array(180., diagnostic('gpu/ga10b', Used='25%')), 'new-writer', 90.)
    assert [point['stamp_s'] for point in window.snapshot('new-writer', 180.1, 90.1)['history']] == [180.]
    window.receive(array(2., diagnostic('gpu/ga10b', Used='25%')), 'new-writer', 91.)
    assert [point['stamp_s'] for point in window.snapshot('new-writer', 2.1, 91.1)['history']] == [2.]


def test_disconnected_joy_and_idle_recorder_are_valid_observations():
    joy = dict(publisher_gid='joy', connected=False, configuring=False, stale=False, age_s=.5)
    assert recent_joy(joy, 'joy', 2.5) == dict(connected=False, configuring=False, remaining_s=2.)
    assert recent_joy(joy, 'previous-joy', 2.5) is None
    assert recent_joy(dict(joy, stale=True), 'joy', 2.5) is None
    sample = dict(state='idle', stale=False, age_s=.5, elapsed_s=None)
    assert recent_recording(dict(status=sample, freshness_s=2.5)) == dict(
        state='idle', elapsed_s=None, remaining_s=2.)
    assert recent_recording(dict(status=dict(sample, stale=True), freshness_s=2.5)) is None
