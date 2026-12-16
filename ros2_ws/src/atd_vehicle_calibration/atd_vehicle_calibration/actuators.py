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


def _motion(samples):
    # VO must agree over the whole window. RPM edges may occur without motion.
    if len(samples) < 3 or samples[-1]['stamp'] - samples[0]['stamp'] < .25:
        return None
    speeds = [row['vo_vx_mps'] for row in samples]
    if max(map(abs, speeds)) <= .03:
        return 'stopped'
    if min(speeds) > .05 and max(speeds) - min(speeds) <= .05:
        return 'moving'
    return None


def _minimum_trials(rows):
    """Compare adjacent held PWM levels, leaving unobserved boundaries unset."""
    trials = defaultdict(list)
    previous, held = [], []

    def observe():
        if not previous or not held or held[-1]['stamp'] - held[0]['stamp'] < 1.:
            return
        old, esc = previous[-1]['esc_us'], held[0]['esc_us']
        if (not 1000 <= esc < 1500 or old > 1500 or old == esc or
                len({r['pwm_stamp'] for r in held}) < MIN_REPORTS):
            return
        before = [r for r in previous if r['stamp'] >= previous[-1]['stamp'] - .4]
        initial = _motion(before)
        if initial == 'stopped' and old > esc:
            kind = 'start'
        elif initial == 'moving' and old < esc:
            kind = 'sustain'
        else:
            return
        tail = [r for r in held if r['stamp'] >= held[-1]['stamp'] - .5]
        outcome = _motion(tail)
        if outcome is None:
            return
        first, last = held[0].get('rpm_edges'), held[-1].get('rpm_edges')
        edges = last - first if first is not None and last is not None and last >= first else None
        gyros = [abs(r['imu_gyro_z_rps']) for r in held if r['imu_gyro_z_rps'] is not None]
        trials[kind, esc].append((outcome, median(r['vo_vx_mps'] for r in tail),
                                  edges, max(gyros, default=None)))

    for row in rows:
        if (not row['valid'] or abs(row['vo_yaw_rate_rps']) > .15 or
                abs(row['imu_gyro_z_rps'] or 0.) > .15):
            observe()
            previous, held = [], []
            continue
        if row['esc_us'] is None:
            continue  # Both sides of a PWM change must have matching reports.
        if held:
            gap = row['stamp'] - held[-1]['stamp']
            same = row['esc_us'] == held[-1]['esc_us']
            continuous = row['segment'] == held[-1]['segment'] and 0 < gap <= (.11 if same else .16)
            if not continuous or not same:
                observe()
                previous, held = held if continuous else [], []
        held.append(row)
    observe()

    def typical(values):
        measured = [v for v in values if v is not None]
        return round(median(measured), 3) if measured else None

    points = {}
    for (kind, esc), samples in sorted(trials.items()):
        outcomes, speeds, edges, gyros = zip(*samples)
        points[kind, esc] = dict(kind=kind, esc_us=esc, moving=outcomes.count('moving'),
                                 stopped=outcomes.count('stopped'), speed_mps=typical(speeds),
                                 rpm_edges=typical(edges), peak_gyro_rps=typical(gyros))
    result = dict(points=list(points.values()), start_us=None, sustain_us=None)
    for (kind, esc), point in points.items():
        weaker = points.get((kind, esc + 1))
        if (point['moving'] >= 2 and not point['stopped'] and weaker and
                weaker['stopped'] >= 2 and not weaker['moving'] and
                not any(p['moving'] for (k, us), p in points.items() if k == kind and us > esc)):
            result[kind + '_us'] = esc
    return result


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
                pico_serial=next(iter(serials), None), minimum_throttle=_minimum_trials(rows))
