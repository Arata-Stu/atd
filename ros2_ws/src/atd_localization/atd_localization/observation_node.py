"""Use native ROS endpoints from offline Python replay and reporting code."""
from concurrent.futures import Future
import inspect
from itertools import count
import json
import os
from pathlib import Path
import subprocess
from threading import RLock
from time import monotonic, sleep
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
from rclpy.duration import Duration
from rclpy.logging import get_logger
from rclpy.qos import QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time


def _ros_type(kind):
    package, role, *_ = kind.__module__.split('.')
    return f'{package}/{role}/{kind.__name__}'


def _encode_qos(profile):
    if isinstance(profile, int):
        profile = QoSProfile(depth=profile)
    fields = ('history', 'depth', 'reliability', 'durability', 'liveliness')
    return {
        **{key: int(getattr(profile, key)) for key in fields},
        **{key: divmod(getattr(profile, key).nanoseconds, 1_000_000_000)
           for key in ('deadline', 'lifespan', 'liveliness_lease_duration')},
        'avoid_ros_namespace_conventions': profile.avoid_ros_namespace_conventions,
    }


def _endpoint(record):
    qos = record['qos_profile']
    for name in ('deadline', 'lifespan', 'liveliness_lease_duration'):
        sec, ns = qos[name]
        qos[name] = Duration(nanoseconds=sec * 1_000_000_000 + ns)
    return SimpleNamespace(**dict(record, qos_profile=QoSProfile(**qos)))


class _Publisher:
    def __init__(self, node, endpoint):
        self.node, self.id = node, endpoint

    def publish(self, message):
        self.node.request('publish', id=self.id, payload=serialize_message(message).hex())

    def get_subscription_count(self):
        return self.node.request('publisher_readers', id=self.id)

    def wait_for_all_acked(self, timeout):
        return self.node.request('publisher_ack', id=self.id, timeout_ns=timeout.nanoseconds)


class _Subscription:
    def __init__(self, node, endpoint):
        self.node, self.id = node, endpoint

    def get_publisher_count(self):
        return self.node.request('subscription_writers', id=self.id)


class _Client:
    def __init__(self, node, endpoint, service_type, topic):
        self.node, self.id = node, endpoint
        self.srv_type, self.srv_name = service_type, topic

    def service_is_ready(self):
        return self.node.request('service_ready', id=self.id)

    def wait_for_service(self, timeout_sec=None):
        deadline = None if timeout_sec is None else monotonic() + timeout_sec
        while not self.service_is_ready():
            if deadline is not None and monotonic() >= deadline:
                return False
            sleep(.05 if deadline is None else max(0., min(.05, deadline - monotonic())))
        return True

    def call_async(self, msg):
        payload = serialize_message(msg).hex()
        call = next(self.node.ids)
        future = Future()

        def cleanup(done):
            if done.cancelled():
                with self.node.lock:
                    if self.node.futures.pop(call, None) is not None:
                        self.node.request('cancel_call', id=self.id, call_id=call)

        future.add_done_callback(cleanup)
        with self.node.lock:
            self.node.futures[call] = (future, self.srv_type.Response, self.id)
            try:
                self.node.request('call', id=self.id, call_id=call, payload=payload)
            except Exception:
                self.node.futures.pop(call, None)
                raise
        return future


class _Timer:
    def __init__(self, period_s, callback, clock):
        self.period = max(1, round(period_s * 1_000_000_000))
        self.callback, self.clock = callback, clock
        self.next = self.previous = None
        self.paused = False

    def cancel(self):
        self.paused = True

    def update(self, ros_now):
        if self.paused:
            return
        now = ros_now if self.clock is None else self.clock.now().nanoseconds
        if self.previous is None or now < self.previous:
            self.next = now + self.period
        self.previous = now
        if now >= self.next:
            self.next += (1 + (now - self.next) // self.period) * self.period
            self.callback()


class ObservationNode:
    """A C++ node owns DDS entities while the caller retains report orchestration."""

    def __init__(self, name, *, ros_args=(), use_sim_time=None):
        executable = Path(get_package_prefix('atd_localization')) / 'lib/atd_localization/observation_node'
        command = [str(executable), name, *ros_args]
        if use_sim_time is not None:
            command += ['--ros-args', '-p', f'use_sim_time:={str(use_sim_time).lower()}']
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                        env={**os.environ, 'RCUTILS_LOGGING_USE_STDOUT': '0'})
        self.ids = count(1)
        self.lock = RLock()
        self.futures = {}
        self.callbacks = {}
        self.timers = []
        self.logger = get_logger(name)

    def request(self, op, **values):
        with self.lock:
            try:
                self.process.stdin.write(json.dumps(dict(op=op, **values)) + '\n')
                self.process.stdin.flush()
                answer = self.process.stdout.readline()
            except (BrokenPipeError, ValueError) as error:
                raise RuntimeError('C++ 観測ノードが終了しました') from error
            if not answer:
                raise RuntimeError(f'C++ 観測ノードから応答がありません（終了コード {self.process.poll()}）')
            reply = json.loads(answer)
            if 'error' in reply:
                raise RuntimeError(reply['error'])
            return reply['value']

    def create_subscription(self, kind, topic, callback, qos):
        with_info = len(inspect.signature(callback).parameters) == 2
        endpoint = next(self.ids)
        with self.lock:
            self.request('subscribe', id=endpoint, topic=topic, type=_ros_type(kind), qos=_encode_qos(qos))
            self.callbacks[endpoint] = (kind, callback, with_info)
        return _Subscription(self, endpoint)

    def destroy_subscription(self, subscription):
        with self.lock:
            self.callbacks.pop(subscription.id, None)
            return self.request('unsubscribe', id=subscription.id)

    def create_publisher(self, kind, topic, qos):
        endpoint = next(self.ids)
        self.request('advertise', id=endpoint, topic=topic, type=_ros_type(kind), qos=_encode_qos(qos))
        return _Publisher(self, endpoint)

    def destroy_publisher(self, publisher):
        return self.request('unadvertise', id=publisher.id)

    def create_client(self, kind, topic):
        endpoint = next(self.ids)
        self.request('client', id=endpoint, topic=topic, type=_ros_type(kind))
        return _Client(self, endpoint, kind, topic)

    def destroy_client(self, client):
        with self.lock:
            for key, (future, _, owner) in list(self.futures.items()):
                if owner == client.id:
                    del self.futures[key]
                    future.cancel()
            return self.request('drop_client', id=client.id)

    def get_node_names_and_namespaces(self):
        return self.request('node_names')

    def get_node_names(self):
        return [name for name, _ in self.get_node_names_and_namespaces()]

    def get_publishers_info_by_topic(self, topic):
        return [_endpoint(record) for record in self.request('publishers', topic=topic)]

    def get_subscriptions_info_by_topic(self, topic):
        return [_endpoint(record) for record in self.request('subscriptions', topic=topic)]

    def get_service_names_and_types(self):
        return list(self.request('services').items())

    def count_publishers(self, topic):
        return self.request('count_publishers', topic=topic)

    def count_subscribers(self, topic):
        return self.request('count_subscriptions', topic=topic)

    def count_services(self, name):
        return self.request('count_services', topic=name)

    def get_fully_qualified_name(self):
        return self.request('qualified_name')

    def get_clock(self):
        return self

    def now(self):
        return Time(nanoseconds=self.request('now'))

    def get_logger(self):
        return self.logger

    def declare_parameter(self, name, value, descriptor=None):
        result = self.request('declare_parameter', name=name, value=value,
                              read_only=bool(descriptor and descriptor.read_only),
                              description=descriptor.description if descriptor else '')
        return SimpleNamespace(value=result)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.request('get_parameter', name=name))

    def create_timer(self, period, callback, *, clock=None):
        timer = _Timer(period, callback, clock)
        self.timers.append(timer)
        return timer

    def spin_once(self, timeout_sec=.1):
        result = self.request('spin', timeout_ns=min(max(0, round(timeout_sec * 1e9)), 1_000_000_000))
        for event in result['events']:
            ident = event['id']
            if event['kind'] == 'response':
                target = self.futures.pop(ident, None)
                if target and target[0].set_running_or_notify_cancel():
                    future, kind, _ = target
                    try:
                        if 'error' in event:
                            raise RuntimeError(event['error'])
                        decoded = deserialize_message(bytes.fromhex(event['payload']), kind)
                    except Exception as error:
                        future.set_exception(error)
                    else:
                        future.set_result(decoded)
            elif ident in self.callbacks:
                kind, callback, with_info = self.callbacks[ident]
                decoded = deserialize_message(bytes.fromhex(event['payload']), kind)
                if with_info:
                    info = event['info']
                    info['publisher_gid']['data'] = bytes.fromhex(info['publisher_gid']['data'])
                    callback(decoded, info)
                else:
                    callback(decoded)
        for timer in self.timers:
            timer.update(result['now_ns'])

    def destroy_node(self):
        try:
            self.process.stdin.close()
        finally:
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1.)
            finally:
                self.process.stdout.close()
