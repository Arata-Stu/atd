"""Reviewable actuator points from a bag with both Pico input and output."""
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from math import degrees
from statistics import median

MAX_SKEW_S = .075
MIN_REPORTS = 3
MAX_POINTS = 50


class PwmStream:
    def __init__(self, reports):
        ordered = {row['stamp']: row for row in reports}
        self.times = sorted(ordered)
        self.reports = [ordered[stamp] for stamp in self.times]

    def match(self, control, stamp):
        # Verify the reported PWM from both sides of the VO/input association.
        # Both CDC streams timestamp host receipt, so avoid borrowing a moving command.
        index = bisect_right(self.times, control['stamp'])
        end = bisect_left(self.times, stamp, lo=index)
        if index == 0 or end == len(self.reports):
            return {}
        bracket = self.reports[index - 1:end + 1]
        before, after = bracket[0], bracket[-1]
        if before['stamp'] < stamp - MAX_SKEW_S or after['stamp'] > stamp + MAX_SKEW_S:
            return {}
        if any(not report['valid'] or report['session'] != before['session']
               or report['serial'].casefold() != control['serial'].casefold() for report in bracket):
            return {}
        return dict(pwm_stamp=before['stamp'], pwm_serial=before['serial'].casefold(),
                    **{key: before[key] if all(report[key] == before[key] for report in bracket) else None
                       for key in ('servo_us', 'esc_us')})


def _limit(points):
    if len(points) <= MAX_POINTS:
        return points
    return [points[round(i * (len(points) - 1) / (MAX_POINTS - 1))] for i in range(MAX_POINTS)]


def candidates(rows, reports, wheelbase, min_speed):
    steer, throttle = defaultdict(dict), defaultdict(dict)
    serials = {row['pwm_serial'] for row in rows if row['pwm_serial'] and
               (row['servo_us'] is not None or row['esc_us'] is not None)}
    if len(serials) > 1:
        return dict(steering=[], forward_throttle=[], status='mixed_pico', wheelbase_m=wheelbase)
    for row in rows:
        if not row['sustained'] or row['pwm_stamp'] is None:
            continue
        stamp, vx, yaw = row['pwm_stamp'], row['vo_vx_mps'], row['vo_yaw_rate_rps']
        servo, esc = row['servo_us'], row['esc_us']
        angle = row['equivalent_steering_rad']
        if servo is not None and angle is not None and vx >= min_speed and row['longitudinal_regime'] == 'steady':
            steer[servo].setdefault(stamp, degrees(angle))
        if esc is not None and (esc < 1500 and vx >= min_speed and row['longitudinal_regime'] == 'steady'
                                or esc == 1500 and abs(vx) <= .03 and abs(yaw) <= .05):
            throttle[esc].setdefault(stamp, row['throttle_raw'])
    steering, straight = [], []
    for servo, samples in steer.items():
        angles = sorted(samples.values())
        if len(angles) < MIN_REPORTS or angles[len(angles) * 4 // 5] - angles[len(angles) // 5] > 5.:
            continue
        angle = round(median(angles), 3)
        point = dict(angle_deg=angle, servo_us=servo, samples=len(angles))
        if abs(angle) <= 1.:
            straight.append(dict(point, angle_deg=0.))
        elif abs(angle) <= 89.99:
            steering.append(point)
    if straight:
        steering.append(max(straight, key=lambda point: point['samples']))
    forward = []
    for esc, samples in throttle.items():
        counts = Counter(samples.values())
        raw, count = counts.most_common(1)[0]
        if count >= MIN_REPORTS and list(counts.values()).count(count) == 1:
            forward.append(dict(ch2_raw=raw, esc_us=esc, samples=count))
    collisions = Counter(point['ch2_raw'] for point in forward)
    forward = [point for point in forward if collisions[point['ch2_raw']] == 1]
    # Keep the most-supported observation when the rounded input would repeat.
    def unique(points, key):
        best = {}
        for point in sorted(points, key=lambda item: -item['samples']):
            best.setdefault(point[key], point)
        return _limit([best[value] for value in sorted(best)])

    steering = unique(steering, 'angle_deg')
    forward = _limit(sorted(forward, key=lambda point: point['ch2_raw']))
    status = 'missing_pwm' if not reports else 'no_matching_samples' if not (steering or forward) else 'available'
    return dict(steering=steering, forward_throttle=forward, status=status, wheelbase_m=wheelbase,
                pico_serial=next(iter(serials), None))
