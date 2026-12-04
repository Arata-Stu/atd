"""Align a bag's local RPM+IMU odometry to the replay's saved map."""
import csv
import json

from atd_mapping.bag_inputs import load_metadata

from .rpm_comparison import (
    EKF_MAX_GAP_NS, RigidPose, StampCursor, interpolate_ekf, planar, recorded_ekf, rotate_xy,
)


def aligned_path(samples, observations, start, end):
    # Keep the first observation of a timestamp so a duplicate does not replace the anchor.
    ordered = {}
    for stamp, frame, point in samples:
        ordered.setdefault(stamp, (frame, point))
    poses = sorted(ordered.items())
    cursor = StampCursor(poses)
    anchors = {}
    for stamp, (mx, my, heading) in observations:
        sample = interpolate_ekf(cursor.bracket(stamp), stamp) if start <= stamp <= end else None
        if sample is None:
            continue
        frame, (x, y, yaw) = sample
        if frame not in anchors:
            angle = heading - yaw
            dx, dy = rotate_xy(x, y, angle)
            anchors[frame] = stamp, mx - dx, my - dy, angle
    segments = []
    previous = None
    for stamp, (frame, (x, y, _)) in poses:
        if frame not in anchors:
            continue
        anchor, tx, ty, angle = anchors[frame]
        if not anchor <= stamp <= end:
            continue
        if previous is None or frame != previous[1] or stamp - previous[0] > EKF_MAX_GAP_NS:
            segments.append([])
        dx, dy = rotate_xy(x, y, angle)
        segments[-1].append([tx + dx, ty + dy])
        previous = stamp, frame
    return segments


def save_overlay(bag, output, stereo):
    samples = recorded_ekf(bag, load_metadata(bag))
    if not samples:
        return {'ekf_issue': 'bag に RPM＋IMU EKF の軌跡がありません。'}

    def observations():
        with (output / 'trajectory.csv').open(newline='') as stream:
            for row in csv.DictReader(stream):
                position = tuple(float(row[k]) for k in ('x_m', 'y_m', 'z_m'))
                orientation = tuple(float(row[k]) for k in ('qx', 'qy', 'qz', 'qw'))
                yield int(row['stamp_ns']), planar(RigidPose.checked(position, orientation))

    segments = aligned_path(samples, observations(), stereo['first_stamp_ns'], stereo['last_stamp_ns'])
    if not segments:
        return {'ekf_issue': '地図上の姿勢と時刻が合う EKF の観測がありません。'}
    path = output / 'ekf.json'
    with path.open('x', encoding='utf-8') as stream:
        json.dump(segments, stream, separators=(',', ':'), allow_nan=False)
    return {'ekf_trajectory': path.name}
