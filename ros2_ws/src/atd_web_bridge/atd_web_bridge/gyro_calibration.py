"""静止校正の観測中だけ D455 の角速度と静的 TF を購読する。"""
from collections import deque
import math
import threading
import time
import uuid

from .drive_monitor import publisher_gid

LEASE_S = 3.
WINDOW_NS = 10_000_000_000
MAX_AGE_NS = 500_000_000


def _stamp(message):
    t = message.header.stamp
    return t.sec * 1_000_000_000 + t.nanosec if t.sec >= 0 and 0 <= t.nanosec < 1_000_000_000 else 0


def _rotation(transforms, frame):
    from atd_vehicle_calibration.inputs import StaticTransformGraph, rotate

    graph = StaticTransformGraph()
    child = frame
    while child != 'base_link':
        if not child or child in graph.parents:
            raise ValueError('invalid static TF path')
        for records in transforms.values():
            if child in records:
                graph.add(records[child])
        if child not in graph.parents:
            raise ValueError('missing transform')
        child = graph.parents[child][0]
    q = graph.transform('base_link', frame)['rotation']
    columns = [rotate(axis, q) for axis in ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))]
    return [list(row) for row in zip(*columns)]


class GyroMonitor:
    """HTTP は観測の有効期限を延長し、購読の作成・破棄は spin スレッドが行う。"""

    def __init__(self, node):
        self.node = node
        self.lock = threading.Lock()
        self.until = 0.
        self.requested = self.active = None
        self.subscriptions = []
        self.transforms = {}
        self.confirmed = set()
        self.samples = deque(maxlen=5000)
        self.temperatures = deque(maxlen=64)
        self._clear()

    def _clear(self):
        self.samples.clear()
        self.temperatures.clear()
        self.frame = self.serial = self.diagnostics_gid = None
        self.last_stamp = self.arrival = 0
        self.session = uuid.uuid4().hex

    def _subscribe(self, topic):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu
        from tf2_msgs.msg import TFMessage

        static = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions.append(self.node.create_subscription(TFMessage, '/tf_static', self.transform, static))
        self.subscriptions.append(self.node.create_subscription(Imu, topic, self.sample, sensor))

    def update(self):
        with self.lock:
            if time.monotonic() >= self.until:
                self.requested = None
            if self.requested == self.active and (self.active is not None or not self.subscriptions):
                return
            for sub in self.subscriptions:
                self.node.destroy_subscription(sub)
            self.subscriptions.clear()
            self.transforms.clear()
            self.confirmed.clear()
            self._clear()
            self.active = self.requested
            if self.active:
                self._subscribe(self.active[0])

    def transform(self, message, info):
        gid = publisher_gid(info)
        with self.lock:
            if not self.active or not gid:
                return
            records = self.transforms.setdefault(gid, {})
            for transform in message.transforms:
                p, q = transform.transform.translation, transform.transform.rotation
                child = transform.child_frame_id
                record = dict(parent=transform.header.frame_id, child=child,
                              translation=(p.x, p.y, p.z), rotation=(q.x, q.y, q.z, q.w))
                if records.get(child) != record:
                    records[child] = record
                    if self.samples:
                        self._clear()

    def sample(self, message, info):
        now = time.monotonic()
        with self.lock:
            if not self.active or now >= self.until or publisher_gid(info) != self.active[1]:
                return
            t, frame = _stamp(message), message.header.frame_id
            v = message.angular_velocity
            covariance = message.angular_velocity_covariance[0]
            if (not frame or frame == 'base_link' or not t or not math.isfinite(covariance) or covariance < 0
                    or not all(map(math.isfinite, (v.x, v.y, v.z)))):
                if self.samples:
                    self._clear()
                return
            if self.samples and (self.frame != frame or t <= self.last_stamp or t - self.last_stamp > MAX_AGE_NS
                                 or now - self.arrival > MAX_AGE_NS / 1e9):
                self._clear()
            self.frame, self.last_stamp, self.arrival = frame, t, now
            self.samples.append((str(t), v.x, v.y, v.z))
            while int(self.samples[0][0]) < t - WINDOW_NS:
                self.samples.popleft()

    def diagnostics(self, message, gid, now_ns):
        # receive_realsense が /camera/camera の diagnostics 配信元を検証済み。
        t = _stamp(message)
        with self.lock:
            if not self.active or not t or not 0 <= now_ns - t <= 3_000_000_000:
                return
            for row in message.status:
                if row.name != 'camera: Temperatures':
                    continue
                serial = row.hardware_id.strip() or None
                if ((self.serial and serial and self.serial != serial)
                        or (self.diagnostics_gid and self.diagnostics_gid != gid)):
                    self._clear()
                self.serial, self.diagnostics_gid = serial or self.serial, gid
                try:
                    value = float(next(item.value for item in row.values if item.key == 'Asic Temperature'))
                except (ValueError, StopIteration):
                    continue
                if math.isfinite(value) and (not self.temperatures or t > int(self.temperatures[-1][0])):
                    self.temperatures.append((str(t), value))

    def _source(self):
        for key in ('camera_gyro_topic', 'camera_imu_topic'):
            count, gid = self.node.observation_source(key, '/camera/camera')
            if count:
                if not gid:
                    return None, 'D455 ジャイロの配信元が一意に確認できません'
                return (self.node.settings[key], gid), ''
        return None, 'Jetson で D455 のジャイロ配信を有効にしてください'

    def snapshot(self):
        source, message = self._source()
        with self.lock:
            now = time.monotonic()
            if now >= self.until or source != self.requested:
                self.active = None
                self._clear()
            self.requested, self.until = source, now + LEASE_S
            if not self.active or not self.samples:
                return dict(window=None, message=message or 'D455 ジャイロの受信を待っています')
            ns = self.node.get_clock().now().nanoseconds
            if not -50_000_000 <= ns - self.last_stamp <= MAX_AGE_NS or now - self.arrival > MAX_AGE_NS / 1e9:
                self._clear()
                return dict(window=None, message='ジャイロの配信時刻を確認してください')
            gids = {bytes(e.endpoint_gid).hex() for e in self.node.get_publishers_info_by_topic('/tf_static')}
            # 一度だけ届く transient local の TF がグラフへの登録に先行することがある。
            # 初回確認までは保持だけし、確認後に切断された配信元は再利用しない。
            departed = self.confirmed - gids
            self.confirmed = self.transforms.keys() & gids
            if departed:
                for gid in departed:
                    del self.transforms[gid]
                self._clear()
                return dict(window=None, message='静的 TF の配信元が変わりました。再取得しています')
            try:
                rotation = _rotation({gid: self.transforms[gid] for gid in self.confirmed}, self.frame)
            except ValueError:
                self._clear()
                return dict(window=None, message='静的 TF で base_link からジャイロへの変換を確認できません')
            temps = [row for row in self.temperatures if self.last_stamp - WINDOW_NS <= int(row[0]) <= ns]
            return dict(window=dict(topic=source[0], frame=self.frame, rotation=rotation, session=self.session,
                                    serial=self.serial, temperatures=temps, samples=list(self.samples)), message='')
