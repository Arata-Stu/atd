"""Jetson内のFTG表示用スナップショットをライブAPIへ渡す。"""
import json


TTL_S = .8
GRID = dict(rows=24, columns=34, cell_m=.1, x_min_m=-.4, y_min_m=-1.7)
GRID_BYTES = GRID['rows'] * GRID['columns'] // 8
MEASUREMENTS = ('input_speed_mps', 'target_speed_mps', 'steering_rad', 'clearance_m')


def finite(value):
    return type(value) in (float, int) and abs(value) <= 1e6


def xy(point):
    return isinstance(point, list) and len(point) == 2 and all(map(finite, point))


def observation(raw, gid):
    if not gid or len(raw) > 8192:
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
                or not isinstance(trajectory, list) or len(trajectory) > 40 or not all(map(xy, trajectory))
                or (center is not None and not xy(center)) or not all(finite(data.get(key)) for key in MEASUREMENTS)
                or not isinstance(encoded, str) or len(encoded) != GRID_BYTES * 2):
            return None
        grid = bytes.fromhex(encoded)
        if len(grid) != GRID_BYTES:
            return None
    except (ValueError, RecursionError):
        return None
    cells = [index * 8 + bit for index, byte in enumerate(grid) if byte for bit in range(8) if byte & (1 << bit)]
    return dict(publisher_gid=gid, stamp_s=stamp * 1e-9, frame=frame, state=state, grid=GRID,
                occupied=cells, trajectory=trajectory, center_target=center,
                **{key: data[key] for key in MEASUREMENTS})


def live_preview(sample, gid, now):
    if not gid or not sample or sample['publisher_gid'] != gid or sample['stale']:
        return None
    stamp_age = now - sample['stamp_s']
    remaining = TTL_S - max(stamp_age, sample['age_s'])
    if stamp_age < 0 or remaining <= 0:
        return None
    current = {key: value for key, value in sample.items() if key not in ('publisher_gid', 'age_s', 'stale')}
    return dict(current, remaining_s=remaining)
