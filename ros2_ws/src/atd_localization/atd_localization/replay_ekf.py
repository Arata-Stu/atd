"""Align a bag's local RPM+IMU odometry to the replay's saved map."""
import csv
import json
from bisect import bisect_left, bisect_right

from atd_mapping.bag_inputs import load_metadata

from .rpm_comparison import (
    EKF_MAX_GAP_NS, RigidPose, StampCursor, interpolate_ekf, planar, recorded_ekf, rotate_xy, wrapped,
)

KEYFRAME_SPACING_NS = 1_000_000_000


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


def _fit_corrections(stamps, targets):
    """Fit corrections with unit-weight map observations and a rate penalty."""
    diagonal = [float(i in targets) for i in range(len(stamps))]
    rhs = [targets.get(i, 0.) for i in range(len(stamps))]
    links = [1e9 / (right - left) for left, right in zip(stamps, stamps[1:])]
    for i, weight in enumerate(links):
        diagonal[i] += weight
        diagonal[i + 1] += weight
    # Solve the tridiagonal normal equations in linear time.
    for i, weight in enumerate(links):
        ratio = weight / diagonal[i]
        diagonal[i + 1] -= ratio * weight
        rhs[i + 1] += ratio * rhs[i]
    rhs[-1] /= diagonal[-1]
    for i in reversed(range(len(links))):
        rhs[i] = (rhs[i] + links[i] * rhs[i + 1]) / diagonal[i]
    return rhs


def _fit_segment(local, fixes):
    cursor = StampCursor((stamp, ('ekf', point)) for stamp, point in list(local.items()))
    anchors = {}
    for stamp, observed in fixes:
        if anchors and stamp - next(reversed(anchors)) < KEYFRAME_SPACING_NS and stamp != fixes[-1][0]:
            continue
        sample = interpolate_ekf(cursor.bracket(stamp), stamp)
        if sample is not None:
            local[stamp] = sample[1]
            anchors[stamp] = observed
    if len(anchors) < 2:
        return []
    first, last = next(iter(anchors)), next(reversed(anchors))
    stamps = sorted(stamp for stamp in local if first <= stamp <= last)
    points = [local[stamp] for stamp in stamps]
    targets = {i: anchors[stamp] for i, stamp in enumerate(stamps) if stamp in anchors}

    # Unwrap the yaw offsets before fitting, then propagate EKF increments
    # using the fitted heading along each edge.
    yaw_offsets = {}
    prior = 0.
    for i, (_, _, yaw) in targets.items():
        prior += wrapped(yaw - points[i][2] - prior)
        yaw_offsets[i] = prior
    yaw = _fit_corrections(stamps, yaw_offsets)
    predicted = [points[0][:2]]
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = rotate_xy(b[0] - a[0], b[1] - a[1], (yaw[i] + yaw[i + 1]) / 2)
        x, y = predicted[-1]
        predicted.append((x + dx, y + dy))
    shift = [_fit_corrections(stamps, {i: point[axis] - predicted[i][axis] for i, point in targets.items()})
             for axis in range(2)]
    return [[x + dx, y + dy] for (x, y), dx, dy in zip(predicted, *shift)]


def corrected_path(samples, observations, start, end):
    """Fit each continuous EKF segment to time-matched saved-map poses."""
    fixes = sorted(dict(observations).items())
    stamps = [stamp for stamp, _ in fixes]
    segments = []
    previous = None
    for stamp, frame, point in sorted(samples, key=lambda sample: sample[0]):
        if not start <= stamp <= end or (previous and stamp == previous[0]):
            continue
        if previous is None or frame != previous[1] or stamp - previous[0] > EKF_MAX_GAP_NS:
            segments.append({})
        segments[-1][stamp] = point
        previous = stamp, frame

    fitted = []
    for segment in segments:
        left = bisect_left(stamps, next(iter(segment)))
        right = bisect_right(stamps, next(reversed(segment)))
        if right - left >= 2 and (points := _fit_segment(segment, fixes[left:right])):
            fitted.append(points)
    return fitted


def load_samples(bag):
    return recorded_ekf(bag, load_metadata(bag))


def save_overlay(bag, output, stereo, *, samples=None):
    if samples is None:
        samples = load_samples(bag)
    if not samples:
        return {'ekf_issue': 'bag に RPM＋IMU EKF の軌跡がありません。'}

    def observations():
        with (output / 'trajectory.csv').open(newline='') as stream:
            for row in csv.DictReader(stream):
                position = tuple(float(row[k]) for k in ('x_m', 'y_m', 'z_m'))
                orientation = tuple(float(row[k]) for k in ('qx', 'qy', 'qz', 'qw'))
                yield int(row['stamp_ns']), planar(RigidPose.checked(position, orientation))

    fixes = list(observations())
    start, end = stereo['first_stamp_ns'], stereo['last_stamp_ns']
    segments = aligned_path(samples, fixes, start, end)
    if not segments:
        return {'ekf_issue': '地図上の姿勢と時刻が合う EKF の観測がありません。'}
    path = output / 'ekf.json'
    with path.open('x', encoding='utf-8') as stream:
        json.dump(segments, stream, separators=(',', ':'), allow_nan=False)
    report = {'ekf_trajectory': path.name}
    corrected = corrected_path(samples, fixes, start, end)
    if corrected:
        path = output / 'ekf_corrected.json'
        with path.open('x', encoding='utf-8') as stream:
            json.dump(corrected, stream, separators=(',', ':'), allow_nan=False)
        report['ekf_corrected_trajectory'] = path.name
    else:
        report['ekf_corrected_issue'] = '同じ EKF 区間に対応する地図上の姿勢が 2 点以上必要です。'
    return report
