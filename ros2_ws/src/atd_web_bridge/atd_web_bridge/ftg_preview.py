"""Jetson内のFTG表示用スナップショットをライブAPIへ渡す。"""
from collections import deque
import json
import re
import threading

from .ftg_tuning import valid as valid_tuning


TTL_S = .8
GRID = dict(rows=24, columns=34, cell_m=.1, x_min_m=-.4, y_min_m=-1.7)
GRID_BYTES = GRID['rows'] * GRID['columns'] // 8
MEASUREMENTS = ('input_speed_mps', 'target_speed_mps', 'steering_rad', 'clearance_m')


def finite(value):
    return type(value) in (float, int) and abs(value) <= 1e6


def xy(point):
    return isinstance(point, list) and len(point) == 2 and all(map(finite, point))


def depth_filter(item):
    counts = ('missing', 'recovered', 'foreground', 'valid3', 'valid5', 'floor_removed', 'floor_added')
    if not isinstance(item, dict) or any(type(item.get(k)) is not int or not 0 <= item[k] <= 10_000_000
                                         for k in counts):
        return None
    n = item['missing']
    if (n > 41 * 62 * 6 or item['recovered'] + item['foreground'] > n
            or item['valid3'] > 8*n or item['valid5'] > 24*n or item['valid3'] > item['valid5']):
        return None
    result = {k: item[k] for k in counts}
    vertical = item.get('vertical')
    keys = ('bands', 'supported', 'near', 'sparse', 'gaps', 'valid', 'samples')
    if (isinstance(vertical, dict) and all(type(vertical.get(k)) is int and 0 <= vertical[k] <= 41*62*6*27
                                          for k in keys)
            and vertical['supported'] <= n - item['foreground'] - item['recovered']
            and vertical['near'] <= 41*62*6
            and vertical['supported'] + vertical['sparse'] + vertical['gaps'] <= vertical['bands'] <= 41*62*6
            and vertical['valid'] <= vertical['samples'] == vertical['bands'] * 27):
        result['vertical'] = {k: vertical[k] for k in keys}
        eye, half = vertical.get('eye_m'), vertical.get('half_height_m')
        if finite(eye) and finite(half) and 0 < half < eye:
            result['vertical'].update(eye_m=eye, half_height_m=half)
    plane = item.get('floor')
    if plane is not None:
        keys = ('height_m', 'delta_m', 'forward', 'left', 'rms_m', 'support')
        if (not isinstance(plane, dict) or not all(finite(plane.get(k)) for k in keys)
                or not 0 <= plane['support'] <= 1 or plane['height_m'] <= 0 or plane['rms_m'] < 0):
            return None
        result['floor'] = {k: plane[k] for k in keys}
    return result


def missing_probes(rows, count, total):
    if not isinstance(rows, list) or len(rows) != count:
        return None
    seen = set()
    for row in rows:
        if not isinstance(row, list) or len(row) != 7:
            return None
        arc, cause, upper, u, v, inner, valid = row
        if (not all(type(n) is int for n in (arc, upper, u, v, inner, valid))
                or not 0 <= arc < total or arc in seen or upper not in (0, 1)
                or not 0 <= u < 65536 or not 0 <= v < 65536):
            return None
        if cause in ('coverage', 'gap'):
            if not 0 <= inner <= 9 or not 1 <= valid <= 9 - inner:
                return None
        elif (cause not in ('edge', 'empty', 'adjacent', 'sparse', 'range', 'spread', 'inconsistent')
              or not 0 <= inner <= 8 or not inner <= valid <= inner + 16):
            return None
        seen.add(arc)
    return rows


def diagnostics(data):
    item = data.get('diagnostics')
    if not isinstance(item, dict):
        return None
    issue, required = item.get('issue'), item.get('required_m')
    passed, rejected = item.get('passed'), item.get('rejected')
    waiting = data.get('state') == 'waiting_input'
    total = item.get('total', 0 if waiting else 21)
    if type(total) is not int or (total != 0 if waiting else total not in range(21, 42, 2)):
        return None
    if (not isinstance(issue, str) or len(issue) > 160 or not finite(required) or required < 0
            or type(passed) is not int or not 0 <= passed <= total or not isinstance(rejected, list)
            or passed + len(rejected) != total):
        return None
    for row in rejected:
        if row == ['horizon']:
            continue
        if (not isinstance(row, list) or len(row) != 4 or not all(map(finite, row[1:]))
                or row[0] not in ('missing', 'outside', 'occluded', 'obstacle')):
            return None
    result = dict(issue=issue, required_m=required, passed=passed, rejected=rejected)
    if 'total' in item:
        result['total'] = total
    if filtered := depth_filter(item.get('depth_filter')):
        probes = missing_probes(item['depth_filter'].get('missing_probes'),
                                sum(r[0] == 'missing' for r in rejected), total)
        if probes is not None:
            filtered['missing_probes'] = probes
        result['depth_filter'] = filtered
    return result


def depth_sample(data, stamp):
    if not isinstance(data, dict):
        return None
    w, h, step = (data.get(key) for key in ('width', 'height', 'step'))
    t, mm = data.get('stamp_ns'), data.get('mm')
    k, origin, axes = (data.get(key) for key in ('intrinsics', 'origin', 'axes'))

    def vector(v, size=3):
        return isinstance(v, list) and len(v) == size and all(map(finite, v))

    if (type(t) is not int or t <= 0 or not 0 <= stamp - t <= 150_000_000
            or type(w) is not int or not 1 <= w <= 128 or type(h) is not int or not 1 <= h <= 96
            or type(step) is not int or not 1 <= step <= 1024
            or not isinstance(mm, str) or len(mm) != w*h*4 or not re.fullmatch('[a-f0-9]+', mm)
            or not vector(k, 4) or min(k[:2]) <= 0 or not vector(origin)
            or not isinstance(axes, list) or len(axes) != 3 or not all(map(vector, axes))
            or any(not finite(data.get(key)) or data[key] <= 0 for key in ('rear_axle_m', 'body_m'))):
        return None
    result = dict(stamp_s=t * 1e-9, width=w, height=h, step=step, mm=mm, intrinsics=k,
                  axes=axes, origin=origin, rear_axle_m=data['rear_axle_m'], body_m=data['body_m'])
    imu = data.get('floor_imu')
    if isinstance(imu, dict):
        state = imu.get('state')
        if state in ('accel', 'gyro', 'tf', 'motion', 'orientation'):
            result['floor_imu'] = {'state': state}
        elif (state == 'ok' and vector(imu.get('up')) and imu['up'][2] > .98
              and abs(sum(n*n for n in imu['up']) - 1) < 1e-5
              and all(type(imu.get(k)) is int and 20 <= imu[k] <= 512 for k in ('accel_samples', 'gyro_samples'))
              and finite(imu.get('rms')) and 0 <= imu['rms'] <= .18
              and finite(imu.get('peak')) and 0 <= imu['peak'] <= .05):
            result['floor_imu'] = {k: imu[k] for k in ('state', 'up', 'accel_samples', 'gyro_samples', 'rms', 'peak')}
    return result


def geometry(data):
    tuning, body = data.get('tuning'), data.get('body')
    if (not valid_tuning(tuning) or not isinstance(body, list) or len(body) != 3
            or not all(finite(v) and 0 < v < 10 for v in body)):
        return {}
    result = dict(tuning=tuning, body=body)
    gap = data.get('gap')
    if (isinstance(gap, list) and len(gap) == 3 and all(map(finite, gap))
            and 0 < gap[0] <= 10 and -1.7 < gap[1] < 0 <= gap[2] < 1.7):
        result['gap'] = gap
    c = data.get('comparison')
    if (isinstance(c, dict) and valid_tuning(c.get('tuning'))
            and type(c.get('passed')) is int and 0 <= c['passed'] <= c['tuning'][3]
            and finite(c.get('speed')) and finite(c.get('clearance'))
            and isinstance(c.get('trajectory'), list) and len(c['trajectory']) <= 62
            and all(map(xy, c['trajectory']))):
        result['comparison'] = {k: c[k] for k in ('tuning', 'passed', 'speed', 'clearance', 'trajectory')}
    return result


def observation(raw, gid):
    if not gid or len(raw) > 73728:
        return None
    try:
        data = json.loads(raw)
        if not isinstance(data, dict):
            return None
        stamp = data.get('stamp_ns')
        frame, state = data.get('frame'), data.get('state')
        trajectory, center = data.get('trajectory'), data.get('center_target')
        encoded = data.get('occupied')
        if (type(stamp) is not int or not 0 < stamp < 1 << 63
                or not isinstance(frame, str) or not 0 < len(frame) <= 128
                or state not in ('waiting_input', 'blocked', 'tracking_gap')
                or not isinstance(trajectory, list) or len(trajectory) > 62 or not all(map(xy, trajectory))
                or (center is not None and not xy(center)) or not all(finite(data.get(key)) for key in MEASUREMENTS)
                or not isinstance(encoded, str) or len(encoded) != GRID_BYTES * 2):
            return None
        grid = bytes.fromhex(encoded)
        if len(grid) != GRID_BYTES:
            return None
    except (ValueError, RecursionError):
        return None
    cells = [index * 8 + bit for index, byte in enumerate(grid) if byte for bit in range(8) if byte & (1 << bit)]
    depth = depth_sample(data.get('depth'), stamp)
    if depth and state != 'waiting_input' and data['depth']['stamp_ns'] != stamp:
        depth = None
    scan = data.get('scan_mm')
    if (depth and state != 'waiting_input' and isinstance(scan, list) and len(scan) == 361
            and all(type(r) is int and 0 <= r < 65536 for r in scan)):
        depth['scan_mm'] = scan
    return dict(publisher_gid=gid, stamp_s=stamp * 1e-9, frame=frame, state=state, grid=GRID,
                depth_enabled='depth' in data, depth=depth,
                occupied=cells, trajectory=trajectory, center_target=center, diagnostics=diagnostics(data),
                **geometry(data), **{key: data[key] for key in MEASUREMENTS})


def live_preview(sample, gid, now):
    if not gid or not sample or sample['publisher_gid'] != gid or sample['stale']:
        return None
    stamp_age = now - sample['stamp_s']
    remaining = TTL_S - max(stamp_age, sample['age_s'])
    if stamp_age < 0 or remaining <= 0:
        return None
    current = {key: value for key, value in sample.items() if key not in ('publisher_gid', 'age_s', 'stale')}
    return dict(current, remaining_s=remaining)


def _packet(raw):
    try:
        data = json.loads(raw) if len(raw) <= 16384 else None
    except (ValueError, RecursionError):
        return None
    if isinstance(data, dict) and type(data.get('stamp_ns')) is int and 0 < data['stamp_ns'] < 1 << 63:
        return data


class FtgEvents:
    """Match a zero target to its exact ROS timestamp, independent of the 5 Hz preview."""
    def __init__(self):
        self.lock = threading.Lock()
        self.recent = deque(maxlen=40)
        self.planner_gid = None
        self.tracking = False
        self.loss = self.matched = self.key = None

    def decision(self, raw, gid):
        data = _packet(raw)
        if not gid or not data or data.get('state') not in ('blocked', 'waiting_input', 'tracking_gap'):
            return
        with self.lock:
            if gid != self.planner_gid:
                self.planner_gid = gid
                self.recent.clear()
                self.loss = self.matched = None
                self.tracking = False
            if data['state'] == 'tracking_gap':
                self.tracking = True
                return
            detail = diagnostics(data)
            clear = data.get('clearance_m', 0)
            if detail is None or not finite(clear) or data.get('target_speed_mps') != 0:
                return
            stamp = data['stamp_ns']
            event = dict(stamp_s=stamp * 1e-9, state=data['state'], clearance_m=clear, diagnostics=detail)
            self.recent.append((stamp, event))
            if self.tracking:
                self.loss = event
            self.tracking = False
            if self.key and self.key[1] == stamp:
                self.matched = event

    def drive(self, raw, gid):
        data = _packet(raw)
        if not gid or not data:
            return None
        stop, plan = data.get('stop_ns'), data.get('zero_plan_ns')
        if (type(stop) is not int or type(plan) is not int or not 0 <= plan <= stop <= data['stamp_ns']
                or any(not isinstance(data.get(k), str) or len(data[k]) > 512 for k in ('message', 'stop_reason'))):
            return None
        with self.lock:
            if self.key != (gid, plan):
                self.key = gid, plan
                self.matched = next((event for stamp, event in reversed(self.recent) if stamp == plan), None)
        return dict(publisher_gid=gid, stamp_s=data['stamp_ns'] * 1e-9, message=data['message'],
                    stop_s=stop * 1e-9, stop_reason=data['stop_reason'], zero_plan_ns=plan)

    def snapshot(self, planner_gid, drive_gid, sample, now):
        drive = live_preview(sample, drive_gid, now)
        with self.lock:
            trusted = planner_gid and planner_gid == self.planner_gid
            if drive:
                key = drive_gid, drive.pop('zero_plan_ns')
                drive['decision'] = self.matched if trusted and key == self.key else None
                drive['decision_missing'] = bool(key[1] and drive['decision'] is None)
            return dict(drive=drive, loss=self.loss if trusted and self.loss and self.loss['stamp_s'] <= now else None)
