"""Jetson 側の観測境界と配信の世代管理を、ROS や実機に依存せず検査する。"""
from math import sqrt
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock, patch

from atd_web_bridge.gyro_calibration import GyroMonitor


def info(source):
    return dict(publisher_gid=dict(data=source))


def header(ns, frame='gyro_optical'):
    sec, nanosec = divmod(ns, 10**9)
    return NS(frame_id=frame, stamp=NS(sec=sec, nanosec=nanosec))


def tf(parent, child, q=(0., 0., 0., 1.)):
    x, y, z, w = q
    return NS(header=NS(frame_id=parent), child_frame_id=child, transform=NS(
        translation=NS(x=0., y=0., z=.1), rotation=NS(x=x, y=y, z=z, w=w)))


class GyroTest(TestCase):
    def setUp(self):
        clock = patch('atd_web_bridge.gyro_calibration.time.monotonic', return_value=1.)
        self.time = clock.start()
        self.addCleanup(clock.stop)
        self.node = Mock(settings=dict(camera_gyro_topic='/raw', camera_imu_topic='/imu'))
        self.node.observation_source.return_value = (1, b'cam'.hex())
        self.node.get_publishers_info_by_topic.return_value = [NS(endpoint_gid=b'tf')]
        self.ns = 1_797_408_037_566_373_535
        self.node.get_clock().now.return_value = NS(nanoseconds=self.ns)
        self.monitor = GyroMonitor(self.node)
        self.monitor._subscribe = Mock(side_effect=lambda topic: self.monitor.subscriptions.extend([topic, 'tf']))
        self.monitor.update()
        self.monitor._subscribe.assert_not_called()
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.monitor.update()
        self.monitor._subscribe.assert_called_once_with('/raw')

    def transforms(self):
        self.monitor.transform(NS(transforms=[tf('base_link', 'camera_link'),
            tf('camera_link', 'gyro_optical', (sqrt(.5), 0., 0., sqrt(.5)))]), info(b'tf'))

    def push(self, offset=0, *, source=b'cam', frame='gyro_optical', z=.03):
        msg = NS(header=header(self.ns+offset, frame), angular_velocity_covariance=[0.]*9,
                 angular_velocity=NS(x=.01, y=.02, z=z))
        self.monitor.sample(msg, info(source))

    def test_static_transform_timestamps_temperature_and_expiry(self):
        self.transforms()
        self.push(-2_500_000)
        self.push()
        status = NS(name='camera: Temperatures', hardware_id='d455',
                    values=[NS(key='Asic Temperature', value='31.5')])
        self.monitor.diagnostics(NS(header=header(self.ns), status=[status]), 'writer', self.ns)
        row = self.monitor.snapshot()['window']
        self.assertEqual(row['samples'], [(str(t), .01, .02, .03) for t in [self.ns-2_500_000, self.ns]])
        self.assertEqual(row['serial'], 'd455')
        self.assertEqual(row['temperatures'], [(str(self.ns), 31.5)])
        self.assertEqual(row['frame'], 'gyro_optical')
        self.assertAlmostEqual(row['rotation'][2][1], 1.)
        self.assertAlmostEqual(row['rotation'][1][2], -1.)
        self.time.return_value += 4
        self.monitor.update()
        self.assertEqual(self.node.destroy_subscription.call_count, 2)
        self.assertIsNone(self.monitor.snapshot()['window'])

    def test_no_implicit_tf_or_reuse_of_missing_writer(self):
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.transforms()
        self.push()
        self.assertTrue(self.monitor.snapshot()['window'])
        self.node.get_publishers_info_by_topic.return_value = []
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.node.get_publishers_info_by_topic.return_value = [NS(endpoint_gid=b'tf')]
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])

    def test_rewinds_writer_changes_angular_rate_and_staleness(self):
        self.transforms()
        self.push(-10, source=b'other')
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.push()
        previous = self.monitor.snapshot()['window']
        self.push(-1)
        current = self.monitor.snapshot()['window']
        self.assertNotEqual(previous['session'], current['session'])
        self.assertEqual(len(current['samples']), 1)
        self.push(z=float('nan'))
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.push()
        self.time.return_value += 1
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.push(-1_000_000_000)
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.push()
        self.node.observation_source.return_value = (1, b'new'.hex())
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.monitor.update()
        self.transforms()
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.push(source=b'new')
        self.assertNotEqual(current['session'], self.monitor.snapshot()['window']['session'])

    def test_cycle_and_conflicting_writers_are_rejected(self):
        self.monitor.transform(NS(transforms=[
            tf('camera_link', 'gyro_optical'), tf('gyro_optical', 'camera_link')]), info(b'tf'))
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.transforms()
        self.node.get_publishers_info_by_topic.return_value.append(NS(endpoint_gid=b'bad'))
        self.monitor.transform(NS(transforms=[tf('other', 'gyro_optical')]), info(b'bad'))
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])

    def test_static_tf_can_arrive_before_graph_discovery(self):
        self.transforms()
        self.node.get_publishers_info_by_topic.return_value = []
        self.push()
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.node.get_publishers_info_by_topic.return_value = [NS(endpoint_gid=b'tf')]
        self.push()
        self.assertEqual(len(self.monitor.snapshot()['window']['samples']), 1)

    def test_fallback_only_when_raw_absent(self):
        self.node.observation_source.return_value = (2, None)
        self.assertIn('配信元', self.monitor.snapshot()['message'])
        self.node.observation_source.side_effect = lambda key, _: (
            (0, None) if key == 'camera_gyro_topic' else (1, b'cam'.hex()))
        self.assertIsNone(self.monitor.snapshot()['window'])
        self.monitor.update()
        self.transforms()
        self.push()
        self.assertEqual(self.monitor.snapshot()['window']['topic'], '/imu')

    def test_ten_seconds_and_frame_change(self):
        self.transforms()
        for i in range(-4400, 1):
            self.push(i * 2_500_000)
        row = self.monitor.snapshot()['window']
        self.assertEqual(len(row['samples']), 4001)
        self.push(2_500_000, frame='other')
        self.assertIsNone(self.monitor.snapshot()['window'])
