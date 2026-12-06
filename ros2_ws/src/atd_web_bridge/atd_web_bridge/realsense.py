"""Read RealSense SDK-ingress diagnostic summaries without subscribing to frames."""
from .diagnostics import diagnostic_level

STREAMS = ('infra1', 'infra2', 'color', 'accel', 'gyro', 'depth')
COUNTERS = ('callback_frames', 'device_counter_frames', 'missing_counter_slots',
            'device_timestamp_frames', 'device_timestamp_gaps')


def _counter(values, key):
    value = values.get(key, '')
    return int(value) if len(value) <= 20 and value.isascii() and value.isdecimal() else None


def ingress_sample(message, gid, previous):
    stamp = message.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if stamp_ns <= 0:
        return None
    if previous and not previous['stale'] and previous['gid'] == gid:
        interval = (stamp_ns - previous['stamp_ns']) / 1e9
        if interval == 0:
            return None
        previous_rows = {row['stream']: row for row in previous['streams']} if interval > 0 else {}
    else:
        interval, previous_rows = 0, {}
    rows = {}
    for status in message.status:
        name = status.name.rsplit(': ', 1)[-1]
        stream, _, suffix = name.partition(' ')
        if suffix != 'SDK ingress' or stream not in STREAMS:
            continue
        values = {item.key: item.value for item in status.values}
        target = _counter(values, 'expected_fps')
        counters = {key: _counter(values, key) for key in COUNTERS}
        if not target or any(value is None for value in counters.values()):
            continue
        level = diagnostic_level(status.level)
        if level is None:
            continue
        row = dict(stream=stream, hardware_id=status.hardware_id, expected_hz=target,
                   level=level, received_hz=None, **counters)
        for key in ('gpu_pointer_checks', 'gpu_mapped_frames'):
            row[key] = _counter(values, key)
        before = previous_rows.get(stream)
        if (before and before['hardware_id'] == row['hardware_id'] and before['expected_hz'] == target
                and all(row[key] >= before[key] for key in COUNTERS)):
            row['received_hz'] = (row['callback_frames'] - before['callback_frames']) / interval
        rows[stream] = row
    return (dict(gid=gid, stamp_ns=stamp_ns, streams=[rows[key] for key in STREAMS if key in rows])
            if rows else None)
