from types import SimpleNamespace as NS

from atd_web_bridge.jetson_bag_diagnostics import BUCKETS, NANO, summarize


def diagnostic(name, **fields):
    return NS(name=f'jetson_stats/{name}', level=0, message='',
              values=[NS(key=key, value=value) for key, value in fields.items()])


def test_full_bag_keeps_peaks_and_gaps_on_recording_clock():
    origin = 42 * NANO
    rows = []
    for i, load in [(2, 40), (3, 91), (4, 43), (5, 41), (8, 50), (9, 48)]:
        message = NS(status=[
            diagnostic('cpu/0', Idle=f'{100 - load}%'),
            diagnostic('gpu/ga10b', Used='70%'),
            diagnostic('mem/ram', Use='3.7G', Total='7.4G', Cached='512M'),
            diagnostic('mem/swap', Use='0.0k'),
        ])
        rows.append((message if i != 4 else None, origin + i * NANO))

    result = summarize(rows, origin, 8000 * NANO)
    assert result['samples'] == 5
    assert result['invalid'] == 1
    assert result['series']['cpu_percent'] == [(2, 40, 1), (3, 91, 1), (9, 48, 3)]
    assert result['series']['ram_percent'] == [(2, 50, 1), (9, 50, 3)]
    assert result['series']['ram_cached_gib'] == [(2, .5, 1), (9, .5, 3)]
    assert result['series']['swap_used_gib'] == [(2, 0, 1), (9, 0, 3)]


def test_report_size_is_bounded_for_a_long_bag():
    origin = NANO
    duration = 10_000 * NANO
    rows = ((NS(status=[diagnostic('gpu/ga10b', Used=f'{i % 101}%')]), origin + i * NANO)
            for i in range(10_001))
    result = summarize(rows, origin, duration)
    points = result['series']['gpu_percent']
    assert len(points) <= 4 * BUCKETS
    assert points[0][0] == 0 and points[-1][0] == 10_000
    assert max(point[1] for point in points) == 100
    assert result['series']['ram_percent'] == []
