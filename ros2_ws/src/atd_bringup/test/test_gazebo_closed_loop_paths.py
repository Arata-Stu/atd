import json
import os
from pathlib import Path
import subprocess
import time

import pytest


def test_native_viewer_aligns_ground_truth_and_draws_and_expires_lookahead():
    rclpy = pytest.importorskip('rclpy')
    from ament_index_python.packages import get_package_prefix
    from atd_interfaces.msg import ControlStatus, LocalizationStatus
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    from rclpy.context import Context
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosgraph_msgs.msg import Clock
    from visualization_msgs.msg import Marker, MarkerArray

    identity = dict(map_id='course', map_sha256='map-hash', hdmap_sha256='hd-hash')
    config = json.dumps(dict(identity=identity, lines=dict(raceline=[[0., 0.], [2., 0.]])))
    executable = Path(get_package_prefix('atd_bringup')) / 'lib/atd_bringup/gazebo_closed_loop_paths'
    domain = 135 + os.getpid() % 20
    process = subprocess.Popen([str(executable), '--ros-args', '-p', 'use_sim_time:=true',
                                '-p', f'verified_reference_json:={json.dumps(config)}'],
                               env={**os.environ, 'ROS_DOMAIN_ID': str(domain)})
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    test = rclpy.create_node('atd_paths_test', context=context)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    world = test.create_publisher(PoseStamped, '/atd/gazebo/ground_truth_pose', 10)
    loc = test.create_publisher(LocalizationStatus, '/localization/status', 10)
    control = test.create_publisher(ControlStatus, '/atd/gazebo/pursuit_status', 10)
    clock = test.create_publisher(Clock, '/clock', 10)
    reference, gt, markers = [], [], []
    test.create_subscription(RosPath, '/atd/gazebo/reference_path', reference.append, latched)
    test.create_subscription(RosPath, '/atd/gazebo/ground_truth_path', gt.append, latched)
    test.create_subscription(MarkerArray, '/atd/gazebo/lookahead_markers', markers.append, 10)

    def wait(predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(test, timeout_sec=.03)
        assert predicate()

    try:
        wait(lambda: reference and all(p.get_subscription_count() for p in (world, loc, control, clock)))
        assert [pose.pose.position.x for pose in reference[-1].poses] == [0., 2.]
        clock.publish(Clock(clock=reference[-1].header.stamp))
        world_sample = PoseStamped()
        world_sample.header.frame_id, world_sample.header.stamp.sec = 'gazebo_world', 1
        world_sample.pose.orientation.w = 1.
        world.publish(world_sample)
        estimate = LocalizationStatus(**identity, state='tracking', session_id='live', epoch=1)
        estimate.header.frame_id, estimate.header.stamp.sec = 'map', 1
        estimate.pose.position.x = 4.
        estimate.pose.position.y = -1.
        estimate.pose.orientation.w = 1.
        loc.publish(estimate)
        tick = Clock()
        tick.clock.sec, tick.clock.nanosec = 1, 100_000_000
        clock.publish(tick)
        def advanced_ground_truth():
            if gt and gt[-1].poses:
                return True
            # The timer may run before the pose subscriptions when DDS /clock leads them.
            seconds, tick.clock.nanosec = divmod(tick.clock.nanosec + 50_000_000, 10**9)
            tick.clock.sec += seconds
            clock.publish(tick)
            return False

        wait(advanced_ground_truth)
        assert gt[-1].poses[0].pose.position.x == 4.
        msg = ControlStatus(**identity, valid=True, controller='pure_pursuit', line='raceline',
                            session_id='live', epoch=1, validity_s=.25, pose=estimate.pose)
        msg.header.frame_id, msg.header.stamp = 'map', gt[-1].header.stamp
        msg.target.x, msg.target.y = 3.7, -1.4
        control.publish(msg)
        wait(lambda: markers and markers[-1].markers[0].action == Marker.ADD)
        sphere, segment = markers[-1].markers
        assert (sphere.pose.position.x, sphere.pose.position.y) == (3.7, -1.4)
        assert [(p.x, p.y) for p in segment.points] == [(4., -1.), (3.7, -1.4)]
        tick.clock.sec, tick.clock.nanosec = divmod(
            msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec + 500_000_000, 10**9)
        clock.publish(tick)
        wait(lambda: markers[-1].markers[0].action == Marker.DELETE)
        assert all(item.action == Marker.DELETE for item in markers[-1].markers)
    finally:
        test.destroy_node()
        rclpy.shutdown(context=context)
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
