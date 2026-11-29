"""実行ファイルと隔離した ROS domain で計画・失効・ライン切替を検証する。"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')
from ament_index_python.packages import get_package_prefix
from atd_interfaces.msg import LocalizationStatus, PlanningStatus
from atd_localization.assets import map_metadata
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def lane(y, end_speed=.5):
    return dict(points=[[0, y], [3, y]], profile=[[0, 0, y, 0, 0, .5, 0], [3, 3, y, 0, 0, end_speed, 0]])


@pytest.fixture
def running_planner(tmp_path):
    context = Context()
    domain = 110 + os.getpid() % 45
    rclpy.init(context=context, domain_id=domain)
    driver = Node('atd_auto_drive', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(driver)
    assets = tmp_path / 'maps/course'
    (assets / 'hdmap').mkdir(parents=True)
    doc = dict(id='course', frame='map', closed=False, source=dict(
        kind='nvidia_offline', metadata_sha256='c'*64, bag='lap', mapping_options=dict(ground_constraint=True),
        inputs=dict(left_image='/left/image', right_image='/right/image', left_info='/left/info',
                    right_info='/right/info', base_frame='base_link', left_frame='left', right_frame='right')),
        lines=dict(custom=lane(0., 0.), centerline=lane(0.), raceline=lane(.15)))
    (assets / 'hdmap/map.json').write_text(json.dumps(doc))
    (assets / 'vgl.json').write_text(json.dumps(dict(
        status='complete', bundle_sha256='d'*64, input_shape=[1, 3, 480, 640], cuvslam_sha256={'test.mdb': 'e'*64})))
    metadata = map_metadata(tmp_path, 'course')
    identity = {key: metadata[key] for key in ('map_id', 'map_sha256', 'hdmap_sha256')}
    processes = []

    def wait(predicate):
        end = time.monotonic() + 5.
        while time.monotonic() < end and not predicate():
            executor.spin_once(timeout_sec=.02)
        assert predicate()

    def start(**parameters):
        executable = Path(get_package_prefix('atd_planning')) / 'lib/atd_planning/planning_monitor'
        command = [str(executable), '--ros-args', '-p', 'map_id:=course', '-p', f'results_root:={tmp_path}']
        for name, value in parameters.items():
            command.extend(('-p', f'{name}:={value}'))
        log = (tmp_path / 'planning_monitor.log').open('w+')
        try:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       env={**os.environ, 'ROS_DOMAIN_ID': str(domain)})
        except Exception:
            log.close()
            raise
        processes.append((process, log))
        received = []
        driver.create_subscription(PlanningStatus, '/planning/status', received.append, 10)
        poses = driver.create_publisher(LocalizationStatus, '/localization/status', 10)
        wait(lambda: poses.get_subscription_count() == 1 and driver.count_publishers('/planning/status') == 1)
        source = LocalizationStatus(**identity, session_id='manual', epoch=1, state='tracking', speed_mps=-.2)
        source.header.frame_id = 'map'
        source.pose.position.x, source.pose.position.y, source.pose.orientation.w = .5, -.15, 1.
        return SimpleNamespace(received=received, poses=poses, source=source, driver=driver,
                               wait=wait, executor=executor, identity=identity)

    yield start

    executor.shutdown()
    driver.destroy_node()
    rclpy.shutdown(context=context)
    for process, log in processes:
        try:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                result = process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise
            log.seek(0)
            assert result in (0, -signal.SIGINT), log.read()
        finally:
            log.close()


def test_reference_messages_and_invalidation(running_planner):
    app = running_planner(line='custom')
    source, received = app.source, app.received

    def send():
        source.header.stamp = app.driver.get_clock().now().to_msg()
        app.poses.publish(source)

    send()
    app.wait(lambda: received and received[-1].valid)
    plan = received[-1]
    assert plan.header.stamp == source.header.stamp and plan.pose == source.pose and plan.line == 'custom'
    assert plan.lateral_error_m == pytest.approx(-.15) and plan.estimated_speed_mps == -.2
    assert plan.trajectory[0].x == .5 and plan.trajectory[-1].x == 2.5
    assert plan.session_id == 'manual' and plan.epoch == 1
    source.hdmap_sha256 = 'c' * 64
    send()
    app.wait(lambda: not received[-1].valid and '地図版' in received[-1].reason)
    assert not received[-1].trajectory and not received[-1].trajectory_speeds_mps
    source.hdmap_sha256 = app.identity['hdmap_sha256']
    source.state, source.epoch = 'lost', 2
    send()
    app.wait(lambda: not received[-1].valid and 'lost' in received[-1].reason)
    source.state = 'tracking'
    send()
    app.wait(lambda: received[-1].valid and received[-1].epoch == 2)
    app.wait(lambda: not received[-1].valid)
    app.poses.publish(source)
    app.wait(lambda: not received[-1].valid and '元観測' in received[-1].reason)


def test_sparse_tf_planner_waits_through_temporal_gaps_and_forwards_failures(running_planner):
    app = running_planner(use_sim_time='true', simulation_freshness='true', allow_sparse_tf='true', line='custom')
    clock = app.driver.create_publisher(Clock, '/clock', QoSProfile(depth=1))
    app.wait(lambda: clock.get_subscription_count() == 1)

    def sim_clock(seconds):
        message = Clock()
        message.clock.sec = seconds
        clock.publish(message)

    def spin():
        deadline = time.monotonic() + .2
        while time.monotonic() < deadline:
            app.executor.spin_once(timeout_sec=.01)

    sim_clock(4)
    spin()
    app.source.header.stamp.sec = 4
    app.poses.publish(app.source)
    app.wait(lambda: app.received and app.received[-1].valid)
    before = len(app.received)
    sim_clock(6)
    spin()
    app.poses.publish(app.source)
    app.source.state = 'stale'
    app.poses.publish(app.source)
    spin()
    assert len(app.received) == before
    app.source.header.stamp.sec = 6
    app.source.state = 'tracking'
    app.poses.publish(app.source)
    app.wait(lambda: app.received[-1].valid and app.received[-1].header.stamp.sec == 6)
    app.source.state, app.source.reason = 'lost', 'VO lost'
    app.poses.publish(app.source)
    app.wait(lambda: not app.received[-1].valid and app.received[-1].reason == 'lost: VO lost')


def test_selected_line_waits_for_verified_writer_and_fresh_pose(running_planner):
    app = running_planner(reference_line_topic='/vehicle/drive_tuning')
    route = app.driver.create_publisher(String, '/vehicle/drive_tuning',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    source, received = app.source, app.received
    source.header.stamp = app.driver.get_clock().now().to_msg()
    app.poses.publish(source)
    app.wait(lambda: any(p.valid and p.line == 'raceline' for p in received))
    app.wait(lambda: route.get_subscription_count() == 1)
    # Request a newer revision, then observe the old pose before allowing a fresh pose.
    cut = app.driver.get_clock().now()
    route.publish(String(data=json.dumps(dict(app.identity, line='centerline', stamp_ns=cut.nanoseconds))))
    app.poses.publish(source)
    start = time.monotonic()
    while time.monotonic() - start < .25:
        app.executor.spin_once(timeout_sec=.01)
    assert not any(p.valid and p.line == 'centerline' for p in received)
    source.header.stamp = app.driver.get_clock().now().to_msg()
    app.poses.publish(source)
    app.wait(lambda: any(p.valid and p.line == 'centerline' for p in received))
    new_plans = [p for p in received if p.valid and p.line == 'centerline']
    assert all(p.header.stamp == source.header.stamp for p in new_plans)
    assert new_plans[-1].trajectory[0].y == 0.
