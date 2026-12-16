"""Parse Isaac ROS jtop diagnostics and retain every observation for the live plots."""
from collections import deque
import math
import re
from statistics import fmean
from threading import Lock

from .diagnostics import diagnostic_level


WINDOW_S = 60.
_RAM = re.compile(r'(\d+(?:\.\d+)?)\s*([kMGT])(?:i?B)?')
_POWER = re.compile(r'(\d+(?:\.\d+)?)\s*(m?W)')
_TEMPERATURE = re.compile(r'^\s*(-?\d+(?:\.\d+)?)C(?:\s|$)')
_TOTAL_RAILS = ('VDD_IN', 'POM_5V_IN', 'ALL')
_MEMORY_SCALES = {'k': 1024.**-2, 'M': 1024.**-1, 'G': 1., 'T': 1024.}


def _percent(values, key):
    raw = values.get(key, '').strip()
    if not raw.endswith('%'):
        return None
    try:
        value = float(raw[:-1])
    except ValueError:
        return None
    return value if 0 <= value <= 100 else None


def _scaled(pattern, raw, scales):
    match = pattern.fullmatch(raw.strip())
    if match:
        value = float(match[1]) * scales[match[2]]
        if math.isfinite(value):
            return value
    return None


def load_sample(message):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    stamp_s = stamp.sec + stamp.nanosec * 1e-9
    if stamp_s <= 0:
        return None
    return dict(stamp_s=stamp_s, **load_values(message))


def load_values(message, *, include_memory_details=False):
    cpus, gpus, temperatures, rails = {}, {}, {}, {}
    ram_used = ram_total = None
    cached = swap_used = None
    for status in message.status:
        if diagnostic_level(status.level) in (None, 3):  # diagnostic_msgs/DiagnosticStatus.STALE
            continue
        values = {entry.key: entry.value for entry in status.values}
        name = status.name
        if name.startswith('jetson_stats/cpu/'):
            idle = _percent(values, 'Idle')
            if idle is not None:
                cpus[name] = 100 - idle
        elif name.startswith('jetson_stats/gpu/'):
            used = _percent(values, 'Used')
            if used is not None:
                gpus[name] = used
        elif name == 'jetson_stats/mem/ram':
            used = _scaled(_RAM, values.get('Use', ''), _MEMORY_SCALES)
            total = _scaled(_RAM, values.get('Total', ''), _MEMORY_SCALES)
            if used is not None and total is not None and 0 <= used <= total and total > 0:
                ram_used, ram_total = used, total
            if include_memory_details:
                cached = _scaled(_RAM, values.get('Cached', ''), _MEMORY_SCALES)
        elif include_memory_details and name == 'jetson_stats/mem/swap':
            swap_used = _scaled(_RAM, values.get('Use', ''), _MEMORY_SCALES)
        elif name.startswith('jetson_stats/temp/'):
            match = _TEMPERATURE.match(status.message)
            if match and math.isfinite(value := float(match[1])):
                temperatures[name.rsplit('/', 1)[-1]] = value
        elif name.startswith('jetson_stats/power/'):
            value = _scaled(_POWER, values.get('Power', ''), {'mW': .001, 'W': 1.})
            if value is not None:
                rails[name.rsplit('/', 1)[-1]] = value

    hottest = max(temperatures, key=temperatures.get) if temperatures else None
    total_rail = next((rail for rail in _TOTAL_RAILS if rail in rails), None)
    power = rails.get(total_rail)
    # jtop reports a synthetic zero total when no rails are available.
    if total_rail == 'ALL' and power == 0 and len(rails) == 1:
        power = None
    result = dict(cpu_percent=fmean(cpus.values()) if cpus else None,
                  gpu_percent=max(gpus.values()) if gpus else None, ram_used_gib=ram_used,
                  ram_total_gib=ram_total, temperature_c=temperatures.get(hottest),
                  temperature_sensor=hottest, power_w=power)
    if include_memory_details:
        result.update(ram_cached_gib=cached, swap_used_gib=swap_used)
    return result


class JetsonLoadWindow:
    def __init__(self, freshness_s):
        self.freshness_s = freshness_s
        self.gid = None
        self.rows = deque(maxlen=512)
        self.lock = Lock()

    def receive(self, message, gid, received_at):
        sample = load_sample(message)
        if not gid or not sample:
            return
        with self.lock:
            if self.rows and (gid != self.gid or sample['stamp_s'] < self.rows[-1][0]['stamp_s']):
                self.rows.clear()
            if self.rows and sample['stamp_s'] == self.rows[-1][0]['stamp_s']:
                return
            self.gid = gid
            self.rows.append((sample, received_at))
            self._prune(sample['stamp_s'])

    def _prune(self, now):
        while self.rows and now - self.rows[0][0]['stamp_s'] > WINDOW_S:
            self.rows.popleft()

    def snapshot(self, gid, now, steady_now):
        with self.lock:
            if not gid or self.gid != gid:
                return None
            self._prune(now)
            history = [row for row, _ in self.rows if row['stamp_s'] <= now]
            if not history:
                return None
            sample, received = self.rows[-1]
            elapsed = max(now - sample['stamp_s'], steady_now - received)
            remaining = max(0., self.freshness_s - elapsed) if sample is history[-1] else 0.
            latest = {name: value if remaining else None for name, value in sample.items() if name != 'stamp_s'}
            return dict(now_s=now, window_s=WINDOW_S, gap_s=self.freshness_s, history=history,
                        remaining_s=remaining, **latest)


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
    result = dict(state=sample['state'], elapsed_s=sample.get('elapsed_s'),
                  remaining_s=max(0., snapshot['freshness_s'] - sample['age_s']))
    if sample['state'] == 'recording' and isinstance(sample.get('bag_path'), str) and sample['bag_path']:
        result['bag_path'] = sample['bag_path']
    return result
