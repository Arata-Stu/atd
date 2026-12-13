"""ROS 2環境で実際の C++ 観測プロセスへ購読とサービス応答を通す。"""
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from atd_interfaces.srv import PicoSettings
from atd_localization.observation_node import ObservationNode


def test_native_observer_receives_stamp_and_completes_service(monkeypatch):
    domain = 170 + os.getpid() % 30
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    driver = Node('observation_driver', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(driver)
    observer = ObservationNode('observation_test', ros_args=['--ros-args', '-p', 'amount:=3'])

    def trigger(_, reply):
        reply.success = True
        reply.message = 'native'
        return reply

    values = [172, 992, 1811, 154, 1006, 1860, 4, 8, 1100, 1516, 1900, 1110, 1921]

    def pico_settings(request, reply):
        assert (request.board_instance_id, request.serial, request.action) == ('mock-boot', 'mock-pico', 'apply')
        assert request.revision == 0x80000001 and list(request.values) == values
        reply.success, reply.message = True, 'mock'
        reply.revision, reply.generation, reply.dirty = request.revision + 1, 17, True
        reply.values = request.values
        return reply

    try:
        assert observer.declare_parameter('amount', 0).value == 3
        received = []
        observer.create_subscription(String, '/observation_input', lambda msg, info: received.append((msg, info)), 10)
        outgoing = observer.create_publisher(String, '/observation_output', 10)
        outgoing_messages = []
        driver.create_subscription(String, '/observation_output', outgoing_messages.append, 10)
        incoming = driver.create_publisher(String, '/observation_input', 10)
        driver.create_service(Trigger, '/observation_check', trigger)
        client = observer.create_client(Trigger, '/observation_check')

        def until(check):
            end = time.monotonic() + 8.
            while time.monotonic() < end and not check():
                executor.spin_once(timeout_sec=.01)
                observer.spin_once(timeout_sec=.01)
            assert check()

        until(lambda: incoming.get_subscription_count() and outgoing.get_subscription_count() and client.service_is_ready())
        assert observer.get_subscriptions_info_by_topic('/observation_input')[0].node_name == 'observation_test'
        incoming.publish(String(data='incoming'))
        outgoing.publish(String(data='outgoing'))
        future = client.call_async(Trigger.Request())
        until(lambda: received and outgoing_messages and future.done())
        message, info = received[0]
        assert message.data == 'incoming' and any(info['publisher_gid']['data'])
        assert info['received_monotonic_ns'] > 0
        assert outgoing_messages[0].data == 'outgoing'
        assert future.result().message == 'native'
        assert observer.count_services('/observation_check') == 1

        # 本物の Pico 設定サービスとは異なるテスト専用名を使う。
        service = '/observation_test/mock_pico_settings'
        driver.create_service(PicoSettings, service, pico_settings)
        settings = observer.create_client(PicoSettings, service)
        until(settings.service_is_ready)
        result = settings.call_async(PicoSettings.Request(
            board_instance_id='mock-boot', serial='mock-pico', action='apply', revision=0x80000001, values=values))
        until(result.done)
        reply = result.result()
        assert reply.success and reply.message == 'mock' and reply.dirty
        assert (reply.revision, reply.generation, list(reply.values)) == (0x80000002, 17, values)
    finally:
        observer.destroy_node()
        executor.shutdown()
        driver.destroy_node()
        rclpy.shutdown(context=context)
