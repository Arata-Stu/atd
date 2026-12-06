"""保存済み bag の jtop 診断を全記録時間の折れ線用に抽出する。"""
import argparse
import json
from pathlib import Path

from .bag_drive_timeline import NANO, inspect
from .jetson_overview import load_values


TOPIC = '/system/jetson/diagnostics'
MESSAGE_TYPE = 'diagnostic_msgs/msg/DiagnosticArray'
METRICS = ('cpu_percent', 'gpu_percent', 'ram_percent', 'ram_cached_gib', 'swap_used_gib')
BUCKETS = 800
GAP_NS = 2_500_000_000


class Series:
    """各時間枠の先頭・末尾・最小・最大を残し、短いピークも保持する。"""

    def __init__(self):
        self.points = []
        self.bucket = None
        self.previous_ns = None
        self.segment = 0
        self.extrema = []

    def finish_bucket(self):
        self.points.extend((round(ns / NANO, 6), value, segment)
                           for ns, value, segment in sorted(set(self.extrema)))

    def add(self, bucket, ns, value):
        if value is None:
            self.previous_ns = None
            return
        if self.previous_ns is None or ns - self.previous_ns > GAP_NS:
            self.segment += 1
        self.previous_ns = ns
        point = (ns, value, self.segment)
        if bucket != self.bucket:
            self.finish_bucket()
            self.bucket = bucket
            self.extrema = [point] * 4
            return
        self.extrema[1] = point
        if value < self.extrema[2][1]:
            self.extrema[2] = point
        if value > self.extrema[3][1]:
            self.extrema[3] = point


def summarize(messages, start_ns, duration_ns):
    series = {key: Series() for key in METRICS}
    samples = invalid = 0
    previous_ns = -1
    for message, receipt in messages:
        ns = receipt - start_ns
        if ns < previous_ns or not 0 <= ns <= duration_ns:
            invalid += 1
            continue
        previous_ns = ns
        values = load_values(message, include_memory_details=True) if message is not None else {}
        used, total = values.get('ram_used_gib'), values.get('ram_total_gib')
        values['ram_percent'] = 100 * used / total if used is not None and total else None
        if any(values.get(key) is not None for key in METRICS):
            samples += 1
        else:
            invalid += 1
        bucket = min(BUCKETS - 1, ns * BUCKETS // max(duration_ns, 1))
        for key, plot in series.items():
            plot.add(bucket, ns, values.get(key))
    for plot in series.values():
        plot.finish_bucket()
    return dict(samples=samples, invalid=invalid, series={key: plot.points for key, plot in series.items()})


def analyze(bag):
    import rosbag2_py
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.serialization import deserialize_message

    start, duration, storage, _, _ = inspect(bag)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    info = next((info for info in reader.get_all_topics_and_types() if info.name == TOPIC), None)
    report = dict(duration_s=duration / NANO, topic=TOPIC)
    if info is None:
        return dict(report, status='absent')
    if info.type != MESSAGE_TYPE or info.serialization_format != 'cdr':
        return dict(report, status='unsupported')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))

    def messages():
        while reader.has_next():
            topic, data, receipt = reader.read_next()
            if topic != TOPIC:
                raise ValueError('対象外の topic が読み出されました')
            try:
                message = deserialize_message(data, DiagnosticArray)
            except (RuntimeError, ValueError, TypeError):
                message = None
            yield message, receipt

    return dict(report, status='ready', **summarize(messages(), start, duration))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(analyze(args.bag.resolve(strict=True)), allow_nan=False))
