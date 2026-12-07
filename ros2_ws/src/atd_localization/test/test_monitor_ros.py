"""ROS 2 を導入した環境で、隔離 domain の標準 ROS メッセージを往復させる。"""
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from atd_interfaces.msg import LocalizationStatus, OperatorEvent
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


@pytest.mark.parametrize(('topic', 'source'), [('/teleop/events', 'joy'), ('/rc/events', 'propo')])
def test_operator_vgl_event_calls_existing_trigger_service(topic, source):
    context = Context()
    domain = 110 + os.getpid() % 50
    rclpy.init(context=context, domain_id=domain)
    driver = Node('vgl_operator_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(driver)
    requests = []

    def trigger(_, response):
        requests.append(True)
        response.success = True
        return response

    driver.create_service(Trigger, '/localization/request_hint', trigger)
    publisher = driver.create_publisher(OperatorEvent, topic, 10)
    executable = Path(get_package_prefix('atd_localization')) / 'lib/atd_localization/vgl_operator_trigger'
    with subprocess.Popen([str(executable)], env={**os.environ, 'ROS_DOMAIN_ID': str(domain)}) as operator:
        def spin_for(seconds, done=lambda: False):
            deadline = time.monotonic() + seconds
            while not done() and time.monotonic() < deadline:
                assert operator.poll() is None
                executor.spin_once(timeout_sec=.05)

        def send(action, event_source=source, age=0):
            event = OperatorEvent(action=action, source=event_source)
            event.header.stamp = (driver.get_clock().now() - Duration(seconds=age)).to_msg()
            publisher.publish(event)

        try:
            spin_for(8, publisher.get_subscription_count)
            assert publisher.get_subscription_count() == 1
            send(OperatorEvent.RECORD_START)
            send(OperatorEvent.VGL_TRIGGER, event_source='wrong-input')
            send(OperatorEvent.VGL_TRIGGER, age=2)
            spin_for(.3)
            assert not requests
            send(OperatorEvent.VGL_TRIGGER)
            spin_for(5, lambda: requests)
            spin_for(.3)
            assert requests == [True]
        finally:
            if operator.poll() is None:
                operator.send_signal(signal.SIGINT)
                try:
                    operator.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    operator.kill()
            executor.shutdown()
            driver.destroy_node()
            rclpy.shutdown(context=context)


@pytest.mark.parametrize('correction_source', ['cuvslam', 'vgl'])
def test_ros_stamped_inputs_result_in_single_signed_observation_and_loss(correction_source):
    context = Context()
    domain = 110 + os.getpid() % 50
    rclpy.init(context=context, domain_id=domain)
    params = dict(map_id='race', map_sha256='a'*64, hdmap_sha256='b'*64, left_info='/test/left',
                  right_info='/test/right', left_frame='l', right_frame='r', image_width=640, image_height=480,
                  max_age_s=5., map_correction_source=correction_source)
    executable = Path(get_package_prefix('atd_localization')) / 'lib/atd_localization/localization_monitor'
    command = [str(executable), '--ros-args']
    for name, value in params.items():
        command += ['-p', f'{name}:={value}']
    monitor = subprocess.Popen(command, env={**os.environ, 'ROS_DOMAIN_ID': str(domain)})
    driver = Node('visual_slam', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(driver)

    def spin_until(predicate):
        deadline = time.monotonic() + 8
        while not predicate() and time.monotonic() < deadline:
            assert monitor.poll() is None
            executor.spin_once(timeout_sec=.05)
        assert predicate()

    try:
        cases = [(PoseWithCovarianceStamped, '/localization/pose_hint'), (Odometry, '/visual_slam/tracking/odometry'),
                 (TFMessage, '/tf'), (DiagnosticArray, '/diagnostics'), (CameraInfo, '/test/left'), (CameraInfo, '/test/right')]
        pubs = [driver.create_publisher(typ, topic, 10) for typ, topic in cases]
        received = []
        requests = []
        def trigger(_, response):
            requests.append(True)
            response.success = True
            return response
        driver.create_service(Trigger, '/localization/request_hint', trigger)
        if correction_source == 'cuvslam':
            driver.create_subscription(PoseWithCovarianceStamped, '/localization/pose_hint', lambda _: None, 10)
        sub = driver.create_subscription(LocalizationStatus, '/localization/status', received.append, 10)
        hint_subscribers = 2 if correction_source == 'cuvslam' else 1
        spin_until(lambda: sub.get_publisher_count() > 0 and pubs[0].get_subscription_count() == hint_subscribers
                   and all(p.get_subscription_count() > 0 for p in pubs[1:]))
        stamp = driver.get_clock().now().to_msg()
        for frame, pub in zip(('l','r'), pubs[-2:]):
            info = CameraInfo(width=640, height=480)
            info.header.stamp, info.header.frame_id = stamp, frame
            pub.publish(info)
        diag = DiagnosticArray(status=[DiagnosticStatus(hardware_id='visual_slam', values=[
            KeyValue(key='vo_status', value='OK'), KeyValue(key='localized_in_exist_map', value='No')])])
        diag.header.stamp = stamp
        pubs[3].publish(diag)
        # Keep the native hint pending across heartbeats with the service ready.
        received.clear()
        spin_until(lambda: sum(m.state == 'waiting_hint' for m in received) >= 10 or requests)
        assert not requests
        assert not any(m.state == 'tracking' for m in received)
        stamp = driver.get_clock().now().to_msg()
        hint = PoseWithCovarianceStamped()
        hint.header.stamp, hint.header.frame_id = stamp, 'map'
        hint.pose.pose.orientation.w = 1.
        pubs[0].publish(hint)
        spin_until(lambda: received and received[-1].state == 'localizing')
        stamp = driver.get_clock().now().to_msg()
        odom = Odometry(child_frame_id='base_link')
        odom.header.stamp, odom.header.frame_id = stamp, 'odom'
        odom.pose.pose.orientation.w = 1.
        odom.pose.pose.position.x = 2.
        odom.twist.twist.linear.x = -.5
        odom.twist.twist.angular.z = .1
        tf = TransformStamped(child_frame_id='odom')
        tf.header.stamp = hint.header.stamp if correction_source == 'vgl' else stamp
        tf.header.frame_id = 'map'
        tf.transform.rotation.w, tf.transform.translation.y = 1., 3.
        diag.status[0].values[1].value = 'No' if correction_source == 'vgl' else 'Yes'
        diag.header.stamp = stamp
        for pub, msg in zip(pubs[1:4], (odom, TFMessage(transforms=[tf]), diag)):
            pub.publish(msg)
        spin_until(lambda: any(m.state == 'tracking' for m in received))
        sample = next(m for m in received if m.state == 'tracking')
        assert (sample.map_id, sample.map_sha256, sample.hdmap_sha256) == ('race','a'*64,'b'*64)
        assert sample.header.stamp == stamp and sample.header.frame_id == 'map'
        assert (sample.pose.position.x, sample.pose.position.y, sample.speed_mps, sample.yaw_rate_rps) == (2., 3., -.5, .1)
        diag.header.stamp = driver.get_clock().now().to_msg()
        diag.status[0].values[0].value = 'Lost'
        pubs[3].publish(diag)
        spin_until(lambda: received[-1].state == 'lost')
        assert received[-1].epoch > sample.epoch
        assert not requests
    finally:
        executor.shutdown()
        driver.destroy_node()
        if monitor.poll() is None:
            monitor.send_signal(signal.SIGINT)
            try:
                monitor.wait(timeout=5)
            except subprocess.TimeoutExpired:
                monitor.kill()
                monitor.wait()
        rclpy.shutdown(context=context)
