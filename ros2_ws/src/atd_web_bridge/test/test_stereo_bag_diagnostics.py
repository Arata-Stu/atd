import struct

from atd_web_bridge.stereo_bag_diagnostics import image_stamp, pair_stamps, summarize


def test_image_stamp_reads_cdr_header_without_decoding_pixels():
    for encoding, endian in [(0, '>'), (1, '<')]:
        header = bytes([0, encoding, 0, 0]) + struct.pack(endian + 'iI', 4, 10)
        assert image_stamp(header) == 4_000_000_010
    assert image_stamp(b'') is None
    assert image_stamp(bytes(12)) is None


def test_gap_and_stereo_pair_estimates():
    ms = 1_000_000
    left = [10 * ms, 30 * ms, 30 * ms, 20 * ms, 50 * ms]
    ordered = sorted(set(left))
    summary = summarize(left, ordered, 10 * ms, 10 * ms)
    assert summary['estimated_missing'] == 1
    assert summary['duplicates'] == summary['backwards'] == 1
    assert summary['gaps'] == [dict(after_s=.02, interval_ms=20, estimated_missing=1)]
    assert summarize([], [], 0, 10 * ms)['estimated_missing'] is None
    pairs = pair_stamps(ordered, [11 * ms, 20 * ms, 40 * ms, 50 * ms], 2.5 * ms)
    assert {key: pairs[key] for key in ('paired', 'left_only', 'right_only', 'tolerance_ms')} == dict(
        paired=3, left_only=1, right_only=1, tolerance_ms=2.5)
    assert pairs['estimated_missing_pairs'] == 2
    assert [(part['paired'], part['left_only'], part['right_only'], part['estimated_missing_pairs'])
            for part in pairs['windows']] == [(2, 0, 0, 2), (0, 1, 0, 0), (1, 0, 1, 0)]


def test_pair_windows_keep_unmatched_frames_at_both_ends():
    period = 10_000_000
    pairs = pair_stamps([period, 3 * period, 4 * period], [2 * period, 3 * period], period / 4)
    assert pairs['estimated_missing_pairs'] is None
    assert [(part['paired'], part['left_only'], part['right_only'])
            for part in pairs['windows']] == [(0, 1, 0), (0, 0, 1), (1, 1, 0)]
