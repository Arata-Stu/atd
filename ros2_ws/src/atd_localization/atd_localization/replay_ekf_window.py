"""Compare RPM/IMU dead reckoning against withheld saved-map poses."""
import csv
import math
from bisect import bisect_right

from .rpm_comparison import EKF_MAX_GAP_NS, interpolate_ekf, rotate_xy, wrapped


def alignment(local, reference):
    x, y, yaw = local
    mx, my, heading = reference
    angle = wrapped(heading - yaw)
    dx, dy = rotate_xy(x, y, angle)
    return mx - dx, my - dy, angle


def transform(point, offset):
    x, y, yaw = point
    tx, ty, angle = offset
    dx, dy = rotate_xy(x, y, angle)
    return tx + dx, ty + dy, wrapped(yaw + angle)


class ReplayEkf:
    def __init__(self, samples, first_stamp, start_s=None, duration_s=None):
        self.stamps = []
        self.poses = []
        self.anchors = {}
        previous_frame = None
        segment = 0
        for stamp, frame, point in sorted(samples, key=lambda sample: sample[0]):
            if self.stamps and stamp == self.stamps[-1]:
                continue
            if not self.stamps or frame != previous_frame or stamp - self.stamps[-1] > EKF_MAX_GAP_NS:
                segment += 1
            self.stamps.append(stamp)
            self.poses.append((segment, point))
            previous_frame = frame

        self.first_stamp = first_stamp
        self.start_s = start_s
        self.duration_s = duration_s
        self.requested_start = None if start_s is None else first_stamp + round(start_s * 1e9)
        self.start = self.end = None
        self.window_segment = self.window_alignment = self.interval = None
        self.rows = []
        self.issue = None
        self.complete = False

    def _matched_pose(self, stamp):
        i = bisect_right(self.stamps, stamp) - 1
        if i < 0:
            return None
        left = self.stamps[i], self.poses[i]
        if left[0] == stamp:
            return left[1]
        if i + 1 == len(self.stamps):
            return None
        return interpolate_ekf((left, (self.stamps[i + 1], self.poses[i + 1])), stamp)

    def observe(self, stamp, reference, interval):
        matched = self._matched_pose(stamp)
        if matched is not None:
            segment, local = matched
            if segment not in self.anchors:
                self.anchors[segment] = stamp, alignment(local, reference)

        if self.requested_start is None or not self.stamps or stamp < self.requested_start or self.complete or self.issue:
            return
        if self.start is None:
            if stamp - self.requested_start > EKF_MAX_GAP_NS:
                self.issue = '指定した開始時刻付近に地図姿勢と EKF の対応がありません。'
                return
            if matched is None:
                return
            self.start = stamp
            if self.duration_s != 0:
                self.end = stamp + round(self.duration_s * 1e9)
            self.window_segment = segment
            self.window_alignment = alignment(local, reference)
            self.interval = interval
        if interval is not self.interval:
            self.issue = '比較区間で地図追跡が途切れました。'
            return
        if matched is None or segment != self.window_segment:
            if matched is not None:
                self.issue = '比較区間で EKF の連続性が失われました。'
            return
        if self.rows and stamp <= self.rows[-1][0]:
            return
        if self.end is not None and stamp - self.end > EKF_MAX_GAP_NS:
            self.issue = '比較区間の終端付近に地図姿勢と EKF の対応がありません。'
            return

        x, y, yaw = transform(local, self.window_alignment)
        mx, my, heading = reference
        self.rows.append((stamp, (stamp - self.start) / 1e9, mx, my, heading, x, y, yaw,
                          math.hypot(x - mx, y - my), math.degrees(wrapped(yaw - heading))))
        self.complete = self.end is not None and stamp >= self.end

    def display(self, stamp):
        """Return the latest recorded pose in map coordinates for each display."""
        i = bisect_right(self.stamps, stamp) - 1
        if i < 0 or stamp - self.stamps[i] > EKF_MAX_GAP_NS:
            return None, None
        t, (segment, local) = self.stamps[i], self.poses[i]
        anchor = self.anchors.get(segment)
        base = (t, transform(local, anchor[1])) if anchor and t >= anchor[0] else None
        window = None
        if (segment == self.window_segment and self.start <= t
                and (self.end is None or t <= self.end)):
            window = t, transform(local, self.window_alignment)
        return base, window

    def dropout_path_to_end(self):
        """Yield the anchored path, including EKF data after the final stereo image."""
        if self.duration_s != 0 or self.start is None:
            return
        yield self.rows[0][5:7]
        for i in range(bisect_right(self.stamps, self.start), len(self.stamps)):
            segment, local = self.poses[i]
            if segment != self.window_segment:
                break
            yield transform(local, self.window_alignment)[:2]

    def save(self, output, *, last_stereo_stamp=None):
        result = dict(start_s=self.start_s, duration_s=self.duration_s, samples=len(self.rows))
        if self.rows:
            path = output / 'ekf_dropout.csv'
            with path.open('x', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(('stamp_ns', 'elapsed_s', 'map_x_m', 'map_y_m', 'map_yaw_rad',
                                 'ekf_x_m', 'ekf_y_m', 'ekf_yaw_rad', 'position_error_m', 'yaw_error_deg'))
                writer.writerows(self.rows)
            result.update(samples_file=path.name, actual_start_s=(self.start - self.first_stamp) / 1e9,
                          measured_duration_s=self.rows[-1][1])
        reaches_tail = (self.duration_s == 0 and not self.issue and len(self.rows) > 1
                        and last_stereo_stamp is not None
                        and self.rows[-1][0] >= last_stereo_stamp - EKF_MAX_GAP_NS)
        if self.complete or reaches_tail:
            result.update(final_position_error_m=self.rows[-1][-2], final_yaw_error_deg=self.rows[-1][-1],
                          max_position_error_m=max(row[-2] for row in self.rows),
                          max_abs_yaw_error_deg=max(abs(row[-1]) for row in self.rows))
        else:
            result['issue'] = self.issue or (
                'bag に RPM＋IMU EKF の観測がありません。' if not self.stamps else
                '指定した区間の全体で地図姿勢と EKF を比較できませんでした。')
        return result
