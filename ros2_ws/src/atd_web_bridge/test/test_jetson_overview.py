from types import SimpleNamespace as NS

from atd_web_bridge.jetson_overview import current_load, load_sample, recent_joy, recent_recording


def diagnostic(path, **fields):
    return NS(name=f'jetson_stats/{path}', level=0,
              values=[NS(key=key, value=value) for key, value in fields.items()])


def test_jtop_parses_stock_cpu_idle_and_gpu_used():
    message = NS(header=NS(stamp=NS(sec=100, nanosec=0)), status=[
        diagnostic('cpu/0', Idle=' 60.00%'), diagnostic('cpu/1', Idle=' 80.00%'),
        diagnostic('cpu/2'), diagnostic('cpu/3', Idle='nan%'), diagnostic('cpu/4', Idle='110%'),
        diagnostic('gpu/ga10b', Used=' 0.00%', Freq='306MHz'),
        diagnostic('gpu/other', Used='invalid%'), diagnostic('mem/ram', Used='30%'),
    ])
    sample = dict(load_sample(message, 'writer'), age_s=.5, stale=False)
    assert current_load(sample, 'writer', 101, 2.5) == dict(cpu_percent=30., gpu_percent=0., remaining_s=1.5)
    assert current_load(sample, 'other-writer', 101, 2.5) is None
    assert current_load(sample, 'writer', 103, 2.5) is None
    assert current_load(sample, 'writer', 99, 2.5) is None
    message.status[6].values[0].value = '42%'
    assert load_sample(message, 'writer')['gpu_percent'] == 42.


def test_disconnected_joy_and_idle_recorder_are_valid_observations():
    joy = dict(publisher_gid='joy', connected=False, configuring=False, stale=False, age_s=.5)
    assert recent_joy(joy, 'joy', 2.5) == dict(connected=False, configuring=False, remaining_s=2.)
    assert recent_joy(joy, 'previous-joy', 2.5) is None
    assert recent_joy(dict(joy, stale=True), 'joy', 2.5) is None
    sample = dict(state='idle', stale=False, age_s=.5, elapsed_s=None)
    assert recent_recording(dict(status=sample, freshness_s=2.5)) == dict(
        state='idle', elapsed_s=None, remaining_s=2.)
    assert recent_recording(dict(status=dict(sample, stale=True), freshness_s=2.5)) is None
