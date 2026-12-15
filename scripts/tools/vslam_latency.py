#!/usr/bin/env python3
"""Jetson の稼働中の D455 → cuVSLAM → 地図上の自己位置の遅延を測る。"""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time


TOPICS = {
    'left': ('/camera/camera/infra1/camera_info', '/camera', 'camera'),
    'right': ('/camera/camera/infra2/camera_info', '/camera', 'camera'),
    'odom': ('/visual_slam/tracking/odometry', '/', 'visual_slam'),
    'status': ('/visual_slam/status', '/', 'visual_slam'),
    'map_pose': ('/localization/status', '/', 'atd_localization_monitor'),
}
CLOCK_TOLERANCE_NS = 10_000_000_000
NSEC_PER_MSEC = 1_000_000


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    sent_ns: int | None
    arrival_ns: int
    monotonic_ns: int
    callback_ms: float | None = None
    track_ms: float | None = None


def publisher_time(source_ns, arrival_ns):
    # A zero DDS source timestamp or a different clock must not become a latency.
    if source_ns and 0 <= arrival_ns - source_ns <= CLOCK_TOLERANCE_NS:
        return source_ns
    return None


def unique_samples(samples):
    counts = Counter(frame.stamp_ns for frame in samples)
    return {frame.stamp_ns: frame for frame in samples
            if frame.stamp_ns > 0 and counts[frame.stamp_ns] == 1}


def interval_ms(start, end, *, signed=False):
    if start is None or end is None:
        return None
    elapsed = end - start
    minimum = -CLOCK_TOLERANCE_NS if signed else 0
    return elapsed / NSEC_PER_MSEC if minimum <= elapsed <= CLOCK_TOLERANCE_NS else None


def distribution(values):
    ordered = sorted(value for value in values if value is not None)
    if not ordered:
        return {'samples': 0}
    return dict(samples=len(ordered), **{
        f'p{pct}': round(ordered[(pct * len(ordered) + 99) // 100 - 1], 3)
        for pct in (50, 95, 99)
    })


def summarize(observations, start, end):
    from atd_localization.replay_inputs import stereo_pairs

    frames = {stream: unique_samples(samples) for stream, samples in observations.items()}
    rows = []
    for l_stamp, r_stamp in stereo_pairs(sorted(frames['left']), sorted(frames['right'])):
        left, right = frames['left'][l_stamp], frames['right'][r_stamp]
        if not start <= max(left.monotonic_ns, right.monotonic_ns) < end:
            continue
        stamp = max(l_stamp, r_stamp)
        odom = frames['odom'].get(stamp)
        pose = frames['map_pose'].get(stamp)
        status = frames['status'].get(stamp)
        info_ns = max(left.sent_ns, right.sent_ns) if left.sent_ns and right.sent_ns else None
        rows.append(dict(
            stereo_stamp_ns=stamp, left_stamp_ns=l_stamp, right_stamp_ns=r_stamp,
            last_camera_info_dds_ns=info_ns,
            odometry_seen=odom is not None, map_pose_seen=pose is not None,
            odometry_dds_ns=odom.sent_ns if odom else None,
            map_pose_dds_ns=pose.sent_ns if pose else None,
            odometry_received_ns=odom.arrival_ns if odom else None,
            map_pose_received_ns=pose.arrival_ns if pose else None,
            image_stamp_to_odometry_publish_ms=interval_ms(stamp, odom.sent_ns) if odom else None,
            image_stamp_to_map_pose_publish_ms=interval_ms(stamp, pose.sent_ns) if pose else None,
            image_stamp_to_odometry_observer_ms=interval_ms(stamp, odom.arrival_ns) if odom else None,
            image_stamp_to_map_pose_observer_ms=interval_ms(stamp, pose.arrival_ns) if pose else None,
            # RealSense publishes CameraInfo after Image. Odometry can precede CameraInfo.
            camera_info_to_odometry_publish_ms=interval_ms(info_ns, odom.sent_ns, signed=True) if odom else None,
            odometry_to_map_pose_publish_ms=interval_ms(odom.sent_ns, pose.sent_ns) if odom and pose else None,
            cuvslam_callback_ms=status.callback_ms if status else None,
            cuvslam_track_ms=status.track_ms if status else None,
        ))

    measured_seconds = (end - start) / 1e9
    odom_count = sum(row['odometry_seen'] for row in rows)
    map_count = sum(row['map_pose_seen'] for row in rows)
    timings = {key: distribution(row[key] for row in rows)
               for key in (rows[0] if rows else {}) if key.endswith('_ms')}
    return dict(
        seconds=round(measured_seconds, 3), stereo_pairs=len(rows),
        stereo_pairs_per_second=round(len(rows) / measured_seconds, 3),
        matched_odometry=odom_count, matched_map_poses=map_count,
        unmatched_odometry=len(rows) - odom_count, unmatched_map_poses=len(rows) - map_count,
        excluded_invalid_or_duplicate_stamps={
            stream: len(samples) - len(frames[stream]) for stream, samples in observations.items()
        },
        observed_messages_including_warmup_and_drain={
            stream: len(samples) for stream, samples in observations.items()
        },
        latency_ms=timings,
    ), rows


def find_publishers(node):
    publishers = {}
    for stream, (topic, namespace, name) in TOPICS.items():
        endpoints = node.get_publishers_info_by_topic(topic)
        if not endpoints:
            continue
        if len(endpoints) != 1 or (endpoints[0].node_namespace, endpoints[0].node_name) != (namespace, name):
            raise RuntimeError(f'{topic} の発行元が車載 localization の構成と一致しません')
        publishers[stream] = bytes(endpoints[0].endpoint_gid)
    return publishers


def collect(seconds, warmup):
    import rclpy
    from atd_interfaces.msg import LocalizationStatus
    from atd_mapping.frames import stamp_ns
    from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo

    def duration_ms(value):
        return value * 1_000 if math.isfinite(value) and value >= 0 else None

    observations = {stream: [] for stream in TOPICS}
    pose_states = Counter()
    maps = set()

    def receiver(stream):
        def receive(message, info):
            arrival_ns, mono_ns = time.time_ns(), time.monotonic_ns()
            gid = (info.get('publisher_gid') or {}).get('data')
            if gid is not None and bytes(gid) != publishers[stream]:
                raise RuntimeError(f'{TOPICS[stream][0]} の発行元が計測中に変わりました')
            if stream == 'map_pose':
                maps.add((message.map_id, message.map_sha256, message.hdmap_sha256))
                pose_states[message.state] += 1
                if message.state != 'tracking':
                    return
            stamp = stamp_ns(message.header.stamp)
            sent_ns = publisher_time(info.get('source_timestamp'), arrival_ns)
            timing = ()
            if stream == 'status':
                timing = (duration_ms(message.node_callback_execution_time), duration_ms(message.track_execution_time))
            observations[stream].append(Sample(stamp, sent_ns, arrival_ns, mono_ns, *timing))
        return receive

    types = dict(left=CameraInfo, right=CameraInfo, odom=Odometry, status=VisualSlamStatus,
                 map_pose=LocalizationStatus)
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node('atd_vslam_latency')
        deadline = time.monotonic() + 10
        publishers = find_publishers(node)
        while len(publishers) != len(TOPICS):
            if time.monotonic() >= deadline:
                missing = ', '.join(TOPICS[key][0] for key in TOPICS if key not in publishers)
                raise RuntimeError(f'車載 localization の topic を確認できません: {missing}')
            rclpy.spin_once(node, timeout_sec=0.2)
            publishers = find_publishers(node)

        qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT)
        for stream, kind in types.items():
            node.create_subscription(kind, TOPICS[stream][0], receiver(stream), qos)
        start = time.monotonic_ns() + round(warmup * 1e9)
        end = start + round(seconds * 1e9)
        drain = end + 2_000_000_000
        print(f'計測中（ウォームアップ {warmup:g} 秒、計測 {seconds:g} 秒）', file=sys.stderr, flush=True)
        while (remaining := drain - time.monotonic_ns()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.05, remaining / 1e9))
        if find_publishers(node) != publishers:
            raise RuntimeError('計測中に発行元が変わりました')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

    summary, rows = summarize(observations, start, end)
    summary.update(map_pose_states_including_warmup_and_drain=dict(pose_states),
                   maps=[dict(id=name, map_sha256=map_sha, hdmap_sha256=hdmap_sha)
                         for name, map_sha, hdmap_sha in sorted(maps)],
                   realsense_cuda_mode=os.environ.get('ATD_REALSENSE_CUDA_MODE'),
                   topics={key: value[0] for key, value in TOPICS.items()})
    return summary, rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=30.0, help='計測時間（秒）')
    parser.add_argument('--warmup', type=float, default=5.0, help='計測前のウォームアップ（秒）')
    parser.add_argument('--output-root', type=Path, default=Path('/data/results/runs/vslam_latency'))
    args = parser.parse_args(argv)
    if not 1 <= args.duration <= 300 or not 0 <= args.warmup <= 60:
        parser.error('計測時間は1～300秒、ウォームアップは0～60秒です')
    try:
        summary, rows = collect(args.duration, args.warmup)
        args.output_root.mkdir(parents=True, exist_ok=True)
        output = Path(tempfile.mkdtemp(prefix=datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S_'), dir=args.output_root))
        if rows:
            with (output / 'latency.csv').open('x', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
        text = json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False)
        with (output / 'summary.json').open('x') as stream:
            stream.write(text + '\n')
    except (OSError, ImportError, RuntimeError) as error:
        print(f'VSLAM latency: {error}', file=sys.stderr)
        return 1
    print(f'保存先 {output}', file=sys.stderr)
    print(text)
    if not summary['latency_ms'].get('image_stamp_to_odometry_publish_ms', {}).get('samples'):
        print('画像時刻と cuVSLAM odometry の DDS 発行時刻を照合できませんでした', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
