"""Jetson の2つの制御器をソフトウェアのみで起動して設定の切替を検証する。"""
import json
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from atd_control.drive_tuning import DEFAULT_DRIVE_TUNING
from atd_interfaces.msg import PlanningStatus, TunedControlStatus, TunedSpeedControlStatus
from geometry_msgs.msg import Point
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def test_tuned_outputs_share_a_revision_and_stop_on_invalid_plan(tmp_path, control_monitor, speed_monitor):
    ctx = Context()
    domain = 101 + os.getpid() % 40
    rclpy.init(context=ctx, domain_id=domain)
    executor = SingleThreadedExecutor(context=ctx)
    owner = Node('atd_auto_drive', context=ctx)
    table = tmp_path / 'table.json'
    table.write_text(json.dumps(dict(schema='atd.throttle_feedforward.v1', input_unit='m/s', output_unit='sbus_raw_ch2',
        usable=True, direction='increasing', interpolation='linear', extrapolation='none', run_id='test',
        proposal_sha256='a'*64, speed_min_mps=.2, speed_max_mps=1.,
        points=[dict(speed_mps=.2, throttle_raw=1100), dict(speed_mps=1., throttle_raw=1200)])))
    control_monitor(domain, profile=str(tmp_path / 'layout.yaml'), drive_tuning='true', max_target_speed_mps='.5')
    speed_monitor(domain, feedforward_path=json.dumps(str(table)), drive_tuning='true', max_target_speed_mps='.5')
    executor.add_node(owner)

    def wait(condition):
        deadline = time.monotonic() + 5.
        while not condition():
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=.01)

    try:
        identity = dict(map_id='odaiba', map_sha256='a'*64, hdmap_sha256='b'*64)
        config = owner.create_publisher(String, '/vehicle/drive_tuning',
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        plans = owner.create_publisher(PlanningStatus, '/planning/status', 10)
        lateral, longitudinal = [], []
        owner.create_subscription(TunedControlStatus, '/control/tuned_steering', lateral.append, 10)
        owner.create_subscription(TunedSpeedControlStatus, '/control/tuned_speed', longitudinal.append, 10)
        wait(lambda: plans.get_subscription_count() == 2 and config.get_subscription_count() == 2
             and owner.count_publishers('/control/tuned_steering') and owner.count_publishers('/control/tuned_speed'))
        plan = PlanningStatus(**identity, session_id='track', line='raceline', valid=True, validity_s=.5,
                              target_speed_mps=.8, estimated_speed_mps=.25, trajectory=[Point(), Point(x=2.)])
        plan.header.frame_id, plan.pose.orientation.w = 'map', 1.

        def select(line, cap, ahead):
            cut = owner.get_clock().now().nanoseconds
            config.publish(String(data=json.dumps(DEFAULT_DRIVE_TUNING.values() | identity | dict(
                stamp_ns=cut, line=line, max_speed_mps=cap, min_lookahead_m=ahead, lookahead_time_s=0.))))
            return cut

        def observe(line):
            plan.line = line
            # The C++ process can receive the durable revision after the first plan.
            end = time.monotonic() + 5.
            while True:
                plan.header.stamp = owner.get_clock().now().to_msg()
                plans.publish(plan)
                attempt = time.monotonic() + .1
                while time.monotonic() < attempt:
                    executor.spin_once(timeout_sec=.01)
                    if all(rows and rows[-1].status.header == plan.header for rows in (lateral, longitudinal)):
                        return
                assert time.monotonic() < end

        first = select('raceline', .5, .4)
        observe('raceline')
        assert lateral[-1].tuning_stamp_ns == longitudinal[-1].tuning_stamp_ns == first
        assert lateral[-1].status.requested_lookahead_m == .4 and longitudinal[-1].status.target_speed_mps == .5
        assert longitudinal[-1].planned_speed_mps == .8 and longitudinal[-1].speed_cap_mps == .5
        assert longitudinal[-1].forward_output_limited
        second = select('centerline', .3, .22)
        plans.publish(plan)  # 変更前の観測を再送する。
        observe('centerline')
        assert lateral[-1].status.requested_lookahead_m == .22 and longitudinal[-1].status.target_speed_mps == .3
        for rows in (lateral, longitudinal):
            assert rows[-1].tuning_stamp_ns == second and rows[-1].status.valid
            assert not any(m.tuning_stamp_ns == second and m.status.line == 'raceline' for m in rows)
        plan.valid, plan.reason = False, '追跡喪失'
        plans.publish(plan)  # 有効な計画と同じ画像時刻の無効化。
        wait(lambda: all(rows[-1].status.reason == '追跡喪失' for rows in (lateral, longitudinal)))
        assert not lateral[-1].status.valid and not longitudinal[-1].status.valid
        assert longitudinal[-1].speed_cap_mps == 0. and not longitudinal[-1].forward_output_limited
    finally:
        executor.shutdown()
        owner.destroy_node()
        rclpy.shutdown(context=ctx)
