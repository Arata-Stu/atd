"""Local-only performance monitor. No subscriptions to sensor payloads or commands."""
from collections import deque
from contextlib import ExitStack
import json
import math
import os
import re
from pathlib import Path
import shutil
import sys
import time
import zlib

import yaml

from atd_web_bridge import monitor_archive as archive

TOPIC = '/atd/monitoring/metrics'


def configuration(path):
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict):
        raise ValueError('監視設定には YAML のマッピングを指定してください')
    limits = config.get('limits', {})
    reserve = config.get('reserve_mib', 512)
    if type(reserve) is not int or reserve < 1 or not isinstance(limits, dict):
        raise ValueError('monitoring.yaml: reserve_mib または limits が不正です')
    for name, values in limits.items():
        if not isinstance(name, str) or not re.fullmatch('[a-z0-9_]{1,64}', name) or not isinstance(values, dict):
            raise ValueError('monitoring.yaml: limits には計測名ごとの閾値を指定してください')
        for key, n in values.items():
            if (key not in ('age_p99_ms', 'duration_p99_ms', 'delivery_p99_ms', 'min_hz') or
                    type(n) not in (float, int) or not math.isfinite(n) or n <= 0):
                raise ValueError(f'monitoring.yaml: {name}.{key} の閾値が不正です')
    if len(limits) > 128:
        raise ValueError('監視の閾値は 128 項目までです')
    return reserve * 1024**2, limits


class Recording:
    """One compressed block per snapshot. Commit its index only after the payload."""
    def __init__(self, root, session, mode, profile, reserve):
        if not archive.ID.fullmatch(session) or root.is_symlink():
            raise ValueError('監視セッションの保存先が不正です')
        self.reserve = reserve
        self.directory = root / session
        self.directory.mkdir(parents=True, exist_ok=False)
        self.meta = dict(session=session, profile=profile, mode=mode)
        self.index = 0
        (self.directory / 'session.json').write_text(json.dumps(
            dict(**self.meta, started_ms=time.time_ns() // 1_000_000)))

    def __enter__(self):
        with ExitStack() as files:
            self.data = files.enter_context((self.directory / 'frames.zlib').open('xb'))
            self.entries = files.enter_context((self.directory / 'index').open('xb'))
            pointer = self.directory / 'current'
            pointer.write_text(self.meta['session'])
            pointer.replace(self.directory.parent / 'latest')
            self.files = files.pop_all()
        return self

    def append(self, frame):
        if shutil.disk_usage(self.directory).free < self.reserve:
            raise OSError('監視記録用の空き容量が不足しています')
        frame.update(self.meta, index=self.index, time_ms=time.time_ns() // 1_000_000)
        while True:
            raw = json.dumps(frame, allow_nan=False, separators=(',', ':'), ensure_ascii=False).encode()
            if len(raw) <= archive.LIMIT:
                break
            if not frame['edges']:
                raise ValueError('監視スナップショットが大きすぎます')
            frame['edges'] = frame['edges'][:len(frame['edges']) // 2]
            frame['warnings'].append('容量制限のため一部の接続を省略しました')
        chunk = zlib.compress(raw, level=1)
        offset = self.data.tell()
        self.data.write(chunk)
        self.data.flush()
        self.entries.write(archive.ENTRY.pack(offset, len(chunk)))
        self.entries.flush()
        self.index += 1

    def __exit__(self, *_):
        self.files.close()
        (self.directory / 'ended').touch()


def _number(value):
    return type(value) in (float, int) and 0 <= value <= 1e20


def parse_report(raw, session):
    if len(raw) > 65536:
        raise ValueError('集計サイズ超過')
    doc = json.loads(raw)
    if not isinstance(doc, dict) or doc.get('session') != session:
        return None
    if (not isinstance(doc['node'], str) or not doc['node'].startswith('/') or
            not isinstance(doc['metrics'], list) or len(doc['metrics']) > 64 or
            not all(_number(doc[key]) for key in ('window_ms', 'pid', 'seq', 'steady_ns'))):
        raise ValueError('集計形式エラー')
    for row in doc['metrics']:
        if (row['kind'] not in ('receive', 'publish', 'output', 'process') or
                not all(isinstance(row[k], str) for k in ('name', 'topic')) or
                not all(_number(row[k]) for k in ('count', 'hz', 'dropped')) or
                (row.get('payload_bps') is not None and not _number(row['payload_bps']))):
            raise ValueError('計測項目エラー')
        for key in ('ipc', 'dds'):
            if row['kind'] != 'receive':
                row[key] = 0
            elif not _number(row[key]):
                raise ValueError('通信件数エラー')
        for key in ('age_ms', 'duration_ms', 'period_ms', 'delivery_ms'):
            if row.get(key) is not None and not all(_number(row[key][k]) for k in
                    ('count', 'mean', 'last', 'p50', 'p95', 'p99', 'min', 'max', 'stddev')):
                raise ValueError('統計値エラー')
            stat = row.get(key)
            if stat and 'limit_ms' in stat and not (
                    _number(stat['limit_ms']) and type(stat['exceeded']) is int and
                    0 <= stat['exceeded'] <= stat['count']):
                raise ValueError('閾値超過件数エラー')
        row.update({k: doc[k] for k in ('node', 'pid', 'window_ms', 'seq', 'steady_ns')})
    return doc


def alerts(row, limits):
    if row['dropped']:
        yield f"{row['name']} 計測サンプル破棄 {row['dropped']} 件"
    for key, threshold in limits.get(row['name'], {}).items():
        if key == 'min_hz':
            if row['hz'] < threshold:
                yield f"{row['name']} {row['hz']:.1f} Hz < {threshold:g} Hz"
        else:
            stat = row.get(key.replace('_p99', ''))
            if not stat:
                yield f"{row['name']} {key} 判定不可（有効な時刻なし）"
            elif stat['p99'] > threshold:
                yield f"{row['name']} {key} {stat['p99']:.2f} ms > {threshold:g} ms"


class Budget:
    # Count observations in completed reports; never average per-window percentiles.
    def __init__(self):
        self.recent = deque(maxlen=128)
        self.count = self.exceeded = 0

    def update(self, stamp, stat):
        self.count += stat['count']
        self.exceeded += stat['exceeded']
        self.recent.append((stamp, stat['count'], stat['exceeded']))
        summary = dict(session=dict(count=self.count, exceeded=self.exceeded))
        for width in (10, 60):
            cutoff = stamp - width * 1_000_000_000
            count = sum(n for t, n, _ in self.recent if t > cutoff)
            exceeded = sum(e for t, _, e in self.recent if t > cutoff)
            summary[f'last{width}'] = dict(count=count, exceeded=exceeded)
        stat['budget'] = summary


class Observations:
    def __init__(self, session, limits):
        self.session, self.limits = session, limits
        self.reports = {}
        self.budgets = {}
        self.consumed = set()
        self.issues = set()
        self.load = None
        self.loaded_at = 0
        self.camera = None
        self.camera_at = 0

    def receive_camera(self, msg, gid):
        from atd_web_bridge.realsense import ingress_sample

        now = time.monotonic_ns()
        previous = self.camera if now - self.camera_at < 2_500_000_000 else None
        sample = ingress_sample(msg, gid, previous)
        if sample and 0 <= time.time_ns() - sample['stamp_ns'] < 2_500_000_000:
            self.camera = dict(sample, stale=False)
            self.camera_at = now

    def receive(self, msg):
        try:
            doc = parse_report(msg.data, self.session)
            if not doc:
                return
            key = doc['node'], doc['pid']
            previous = self.reports.get(key)
            if previous and doc['seq'] <= previous['seq']:
                return
            if previous and key not in self.consumed:
                self.issues.add(key[0] + ' 保存周期内に複数の集計を受信。最新のみ表示します')
            if previous and doc['seq'] > previous['seq'] + 1:
                self.issues.add(key[0] + ' 集計メッセージに欠番があります')
            if previous or len(self.reports) < 64:
                if not 0 <= time.monotonic_ns() - doc['steady_ns'] <= 2_500_000_000:
                    self.issues.add(key[0] + ' 期限切れの集計を除外しました')
                    return
                for row in doc['metrics']:
                    for field, limit in self.limits.get(row['name'], {}).items():
                        stat = row.get(field.replace('_p99', ''))
                        if field == 'min_hz' or not stat:
                            continue
                        if stat.get('limit_ms') != limit:
                            self.issues.add(row['name'] + ' 閾値の設定が一致しません')
                            continue
                        budget_id = (key, row['name'], field)
                        if budget_id not in self.budgets:
                            self.budgets[budget_id] = Budget()
                        self.budgets[budget_id].update(doc['steady_ns'], stat)
                self.reports[key] = doc
                self.consumed.discard(key)
            else:
                self.issues.add('計測ノード数の上限を超えました')
        except (ValueError, KeyError, TypeError, RecursionError, OverflowError):
            self.issues.add('形式が不正な集計メッセージを除外しました')

    def snapshot(self, transport):
        now = time.monotonic_ns()
        rows = []
        for key, doc in list(self.reports.items()):
            if not 0 <= now - doc['steady_ns'] <= 2_500_000_000:
                self.issues.add(key[0] + ' 集計の更新が途絶えました')
                del self.reports[key]
                self.consumed.discard(key)
                continue
            rows.extend(doc['metrics'])
            self.consumed.add(key)
        rows.sort(key=lambda m: (m['node'], m['name']))
        for missing in self.limits.keys() - {row['name'] for row in rows}:
            self.issues.add(missing + ' 判定不可（計測点なし）')
        warnings = sorted(self.issues)
        self.issues.clear()
        for row in rows:
            warnings.extend(alerts(row, self.limits))
        diagnostics = list(transport['diagnostics'])
        camera = []
        if self.camera and now - self.camera_at < 2_500_000_000:
            fields = ('stream', 'expected_hz', 'received_hz', 'callback_frames', 'missing_counter_slots',
                      'device_timestamp_gaps', 'device_timestamp_frames', 'device_counter_frames')
            camera = [{key: stream[key] for key in fields} for stream in self.camera['streams']]
        if not rows and not camera:
            diagnostics.append('計測ノードからの統計を待っています')
        return dict(metrics=rows, camera=camera, edges=transport['edges'], warnings=warnings, diagnostics=diagnostics,
                    load=self.load if now - self.loaded_at < 2_500_000_000 else None)


def graph(node, topics):
    """Candidate endpoint pairs from local graph cache; never subscribe to their payloads."""
    def name(endpoint):
        return endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name

    edges = []
    for topic in sorted(topics):
        writers = node.get_publishers_info_by_topic(topic)
        readers = node.get_subscriptions_info_by_topic(topic)
        for writer in writers:
            for reader in readers:
                if writer.topic_type != reader.topic_type:
                    continue
                edges.append(dict(topic=topic, publisher=name(writer), subscriber=name(reader),
                                  transport='Unknown', evidence='ROS graph', latency_ms=None, hz=None,
                                  reason='同じ型の公開・購読候補。QoS の適合や実際の配信は未確認'))
                if len(edges) == 256:
                    return edges
    return edges


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from .monitor_transport import TransportMonitor

    profile, reserve = sys.argv[1:3]
    mode, session = os.environ['ATD_MONITORING'], os.environ['ATD_MONITORING_SESSION']
    limits = json.loads(os.environ['ATD_MONITORING_LIMITS'])
    state = Observations(session, limits)
    with ExitStack() as stack:
        recording = stack.enter_context(Recording(archive.ROOT, session, mode, profile, int(reserve)))
        transport = TransportMonitor(mode, recording.directory)
        stack.callback(transport.close)
        os.environ.pop('FASTDDS_STATISTICS', None)
        transport.start()
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('atd_communication_monitor', start_parameter_services=False,
                                 enable_rosout=False)
        stack.callback(node.destroy_node)
        qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, TOPIC, state.receive, qos)
        if os.environ.get('ATD_SERIAL_ACCESS') == '1':
            from diagnostic_msgs.msg import DiagnosticArray
            from atd_web_bridge.jetson_overview import load_sample

            def receive_camera(msg, info):
                raw = info.get('publisher_gid')
                gid = bytes(raw.get('data', b'') if isinstance(raw, dict) else raw or b'')
                endpoints = node.get_publishers_info_by_topic('/diagnostics')
                if gid and any(ep.node_namespace == '/camera' and ep.node_name == 'camera' and
                               bytes(ep.endpoint_gid) == gid for ep in endpoints):
                    state.receive_camera(msg, gid)

            def receive_load(msg):
                sample = load_sample(msg)
                if sample:
                    state.load, state.loaded_at = sample, time.monotonic_ns()

            node.create_subscription(DiagnosticArray, '/diagnostics', receive_camera, qos)
            node.create_subscription(DiagnosticArray, '/system/jetson/diagnostics', receive_load, qos)
        cached_edges = []
        next_graph = 0.

        def save():
            nonlocal cached_edges, next_graph
            frame = state.snapshot(transport.snapshot())
            if not frame['edges']:
                if time.monotonic() >= next_graph:
                    topics = {row['topic'] for row in frame['metrics'] if row['topic'].startswith('/')}
                    try:
                        topics.update(topic for topic, _ in node.get_topic_names_and_types()
                                      if topic.startswith('/camera/camera/'))
                        cached_edges = graph(node, topics)
                    except (ValueError, RuntimeError) as exc:
                        cached_edges = []
                        frame['diagnostics'].append('ROS graph: ' + str(exc))
                    next_graph = time.monotonic() + 5 if topics else 0.
                frame['edges'] = cached_edges
            recording.append(frame)

        print(f'ATD Monitor {mode}: {recording.directory}', flush=True)
        node.create_timer(1., save)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
