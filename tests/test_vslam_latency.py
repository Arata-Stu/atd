import json
from pathlib import Path
import runpy


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/tools/vslam_latency.py'
LATENCY = runpy.run_path(str(SCRIPT))
Sample = LATENCY['Sample']
BASE_NS = 1_800_000_000_000_000_000


def sample(stamp_ms, sent_ms, *, arrival_ms=None, mono_ms=100, callback_ms=None, track_ms=None):
    stamp = BASE_NS + stamp_ms * 1_000_000
    sent = BASE_NS + sent_ms * 1_000_000 if sent_ms is not None else None
    arrival = BASE_NS + (arrival_ms if arrival_ms is not None else sent_ms + 1) * 1_000_000
    return Sample(stamp, sent, arrival, mono_ms * 1_000_000, callback_ms, track_ms)


def summarize(**observations):
    streams = {stream: observations.get(stream, []) for stream in LATENCY['TOPICS']}
    return LATENCY['summarize'](streams, 50_000_000, 150_000_000)


def test_uses_latest_stereo_stamp_and_separates_publish_from_observer():
    summary, rows = summarize(
        left=[sample(100, 106)], right=[sample(101, 107)],
        odom=[sample(100, 114), sample(101, 120, arrival_ms=122, mono_ms=155)],
        map_pose=[sample(101, 123)], status=[sample(101, 121, callback_ms=6, track_ms=4)],
    )
    assert summary['stereo_pairs'] == summary['matched_odometry'] == summary['matched_map_poses'] == 1
    row = rows[0]
    assert row['stereo_stamp_ns'] == BASE_NS + 101_000_000
    assert row['image_stamp_to_odometry_publish_ms'] == 19
    assert row['image_stamp_to_odometry_observer_ms'] == 21
    assert row['camera_info_to_odometry_publish_ms'] == 13
    assert row['image_stamp_to_map_pose_publish_ms'] == 22
    assert row['odometry_to_map_pose_publish_ms'] == 3
    assert row['cuvslam_track_ms'] == 4
    assert summary['latency_ms']['cuvslam_callback_ms'] == dict(samples=1, p50=6, p95=6, p99=6)


def test_cuts_input_window_but_drains_outputs_and_counts_missing_outputs():
    summary, _ = summarize(
        left=[sample(20, 25, mono_ms=20), sample(100, 105), sample(120, 125)],
        right=[sample(20, 25, mono_ms=20), sample(100, 106), sample(120, 126)],
        odom=[sample(100, 145, mono_ms=200)],
    )
    assert summary['stereo_pairs'] == 2
    assert summary['matched_odometry'] == summary['unmatched_odometry'] == 1
    assert summary['matched_map_poses'] == 0
    assert summary['latency_ms']['image_stamp_to_odometry_publish_ms']['samples'] == 1
    assert summary['latency_ms']['image_stamp_to_map_pose_publish_ms'] == {'samples': 0}


def test_missing_dds_timestamp_has_no_publish_latency_and_duplicates_are_excluded():
    summary, rows = summarize(
        left=[sample(100, 107), sample(112, 120)], right=[sample(100, 108), sample(112, 121)],
        odom=[sample(100, None, arrival_ms=125), sample(112, 127), sample(112, 130)],
    )
    assert summary['excluded_invalid_or_duplicate_stamps']['odom'] == 2
    assert summary['matched_odometry'] == 1
    assert rows[0]['image_stamp_to_odometry_publish_ms'] is None
    assert rows[0]['image_stamp_to_odometry_observer_ms'] == 25


def test_rejects_cross_clock_age_and_preserves_signed_camera_info_offset():
    timing = LATENCY['publisher_time']
    assert timing(0, BASE_NS) is None
    assert timing(BASE_NS + 1, BASE_NS) is None
    assert timing(BASE_NS - 11_000_000_000, BASE_NS) is None
    assert LATENCY['interval_ms'](BASE_NS, BASE_NS - 1) is None
    _, rows = summarize(
        left=[sample(100, 125)], right=[sample(100, 126)], odom=[sample(100, 124)],
    )
    assert rows[0]['camera_info_to_odometry_publish_ms'] == -2


def test_cli_saves_observer_timing_and_reports_missing_publish_timestamp(monkeypatch, tmp_path):
    result = summarize(
        left=[sample(100, 107)], right=[sample(100, 108)], odom=[sample(100, None, arrival_ms=125)],
    )
    main = LATENCY['main']
    monkeypatch.setitem(main.__globals__, 'collect', lambda duration, warmup: result)
    assert main(['--output-root', str(tmp_path)]) == 2
    summary = json.loads(next(tmp_path.glob('*/summary.json')).read_text())
    assert summary['latency_ms']['image_stamp_to_odometry_observer_ms']['p50'] == 25
    assert next(tmp_path.glob('*/latency.csv')).is_file()
