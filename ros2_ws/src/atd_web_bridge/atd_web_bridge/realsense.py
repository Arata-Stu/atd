"""Read RealSense SDK-ingress diagnostic summaries without subscribing to frames."""
from .diagnostics import diagnostic_level

STREAMS = ('infra1', 'infra2', 'color', 'accel', 'gyro', 'depth')
COUNTERS = ('callback_frames', 'device_counter_frames', 'missing_counter_slots',
            'device_timestamp_frames', 'device_timestamp_gaps')
EMITTER_COUNTS = ('off', 'on', 'unknown', 'mismatch', 'incomplete', 'gaps', 'late',
                  'checks', 'repeats', 'stereo', 'depth', 'missing_id',
                  'unknown_left', 'unknown_right', 'unknown_depth')
EVIDENCE = tuple(f'{phase}_{metric}_{field}' for phase in ('off', 'on')
                 for metric in ('ir', 'valid') for field in ('sum', 'samples'))


def _counter(values, key):
    value = values.get(key, '')
    return int(value) if len(value) <= 20 and value.isascii() and value.isdecimal() else None


def _emitter(values, before, interval):
    history = values.get('emitter_history')
    if history is None or len(history) > 32 or set(history) - set('01-X?'):
        return None
    counts = {key: _counter(values, 'emitter_' + key) for key in EMITTER_COUNTS + EVIDENCE}
    if any(value is None for value in counts.values()) or counts['repeats'] > counts['checks']:
        return None
    result = dict(counts=counts, history=history, last=_counter(values, 'emitter_last'), window=None)
    previous = before and before.get('emitter')
    if not previous or interval <= 0:
        return result
    delta = {key: value - previous['counts'][key] for key, value in counts.items()}
    if min(delta.values()) < 0 or delta['repeats'] > delta['checks']:
        return result
    window = {key: delta[key] for key in EMITTER_COUNTS}
    for phase in ('off', 'on'):
        for metric in ('ir', 'valid'):
            key = f'{phase}_{metric}'
            n = delta[key + '_samples']
            window[key] = delta[key + '_sum'] / n if n else None
    window['stereo_hz'] = delta['stereo'] / interval
    window['depth_hz'] = delta['depth'] / interval
    result['window'] = window
    return result


def remaining_s(sample, now_ns, freshness_s):
    source_age = (now_ns - sample['stamp_ns']) / 1e9
    if source_age < 0:
        return 0.
    age = max(source_age, sample['source_age_s'] + sample['age_s'])
    return max(0., freshness_s - age)


def ingress_sample(message, gid, previous):
    stamp = message.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if stamp_ns <= 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    if previous and previous['gid'] == gid:
        interval = (stamp_ns - previous['stamp_ns']) / 1e9
        if interval == 0:
            return None
        if interval < 0 and not previous['stale']:
            return None
        previous_rows = {} if previous['stale'] else {row['stream']: row for row in previous['streams']}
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
        continuous = (before and before['hardware_id'] == row['hardware_id'] and before['expected_hz'] == target
                      and all(row[key] >= before[key] for key in COUNTERS))
        if continuous:
            row['received_hz'] = (row['callback_frames'] - before['callback_frames']) / interval
        if stream == 'depth' and 'emitter_history' in values:
            row['emitter'] = _emitter(values, before if continuous else None, interval)
        rows[stream] = row
    return (dict(gid=gid, stamp_ns=stamp_ns, streams=[rows[key] for key in STREAMS if key in rows])
            if rows else None)
