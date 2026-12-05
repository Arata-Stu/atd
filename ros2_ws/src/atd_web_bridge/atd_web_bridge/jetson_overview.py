"""Read the small set of observed Jetson values needed by the live monitor."""
import math
from statistics import fmean


def _percent(values, key):
    raw = values.get(key, '').strip()
    if not raw.endswith('%'):
        return None
    try:
        value = float(raw[:-1])
    except ValueError:
        return None
    return value if 0 <= value <= 100 else None


def load_sample(message, gid):
    cpus, gpus = {}, {}
    for status in message.status:
        if status.level == 3:  # diagnostic_msgs/DiagnosticStatus.STALE
            continue
        values = {entry.key: entry.value for entry in status.values}
        if status.name.startswith('jetson_stats/cpu/'):
            idle = _percent(values, 'Idle')
            if idle is not None:
                cpus[status.name] = 100 - idle
        elif status.name.startswith('jetson_stats/gpu/'):
            used = _percent(values, 'Used')
            if used is not None:
                gpus[status.name] = used
    if not cpus and not gpus:
        return None
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    return dict(gid=gid, stamp_s=stamp.sec + stamp.nanosec * 1e-9,
                cpu_percent=fmean(cpus.values()) if cpus else None,
                gpu_percent=max(gpus.values()) if gpus else None)


def current_load(sample, gid, now, freshness):
    if not gid or not sample or sample['gid'] != gid or sample['stale']:
        return None
    stamp = sample['stamp_s']
    if not math.isfinite(stamp) or not 0 < stamp <= now:
        return None
    remaining = freshness - max(now - stamp, sample['age_s'])
    if remaining <= 0:
        return None
    return dict(cpu_percent=sample['cpu_percent'], gpu_percent=sample['gpu_percent'], remaining_s=remaining)


def recent_joy(sample, gid, freshness):
    if not gid or not sample or sample.get('publisher_gid') != gid or sample['stale']:
        return None
    connected = sample.get('connected')
    if type(connected) is not bool:
        return None
    return dict(connected=connected, configuring=bool(sample.get('configuring')),
                remaining_s=max(0., freshness - sample['age_s']))


def recent_recording(snapshot):
    sample = snapshot['status']
    if not sample or sample['stale']:
        return None
    return dict(state=sample['state'], elapsed_s=sample.get('elapsed_s'),
                remaining_s=max(0., snapshot['freshness_s'] - sample['age_s']))
