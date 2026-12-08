from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from atd_bringup.replay_gt_source import store_ground_truth
from atd_bringup.replay_inputs import (
    DEPTH_FRAME, DEPTH_INFO, DEPTH_TOPIC, IMU_TOPIC, INFRA_FRAMES, STEREO_WORKFLOW,
    ImuProfile, recorded_ekf, select_bag, validate_bag,
)


class RecordedEkfTests(unittest.TestCase):
    def test_reads_recorded_ekf_with_header_time_and_valid_rear_axle_pose(self):
        topic = '/localization/rpm_imu/odom'
        metadata = dict(storage_identifier='mcap', topics_with_message_count=[
            dict(topic_metadata=dict(name=topic, type='nav_msgs/msg/Odometry'), message_count=3)])
        def odom(child, w):
            pose = SimpleNamespace(position=SimpleNamespace(x=1., y=2., z=0.),
                                   orientation=SimpleNamespace(x=0., y=0., z=0., w=w))
            return SimpleNamespace(child_frame_id=child, pose=SimpleNamespace(pose=pose),
                                   header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=345),
                                                          frame_id='ekf_origin'))
        reader = Mock()
        reader.has_next.side_effect = [True, True, True, False]
        reader.read_next.side_effect = [(topic, odom('camera_link', 1.), 4),
                                        (topic, odom('base_link', 0.), 5),
                                        (topic, odom('base_link', 1.), 6)]
        storage_filter = Mock()
        modules = {
            'rosbag2_py': SimpleNamespace(SequentialReader=lambda: reader, StorageOptions=Mock(),
                                          ConverterOptions=Mock(), StorageFilter=storage_filter),
            'nav_msgs.msg': SimpleNamespace(Odometry=object()),
            'rclpy.serialization': SimpleNamespace(deserialize_message=lambda msg, kind: msg),
        }
        with patch.dict(sys.modules, modules), patch('atd_bringup.replay_inputs.load_metadata', return_value=metadata):
            self.assertEqual(recorded_ekf(Path('/test/bag')), [(12_000_000_345, 'ekf_origin', (1., 2., 0.))])
        storage_filter.assert_called_once_with(topics=[topic])


class ReplaySelectionTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.names = ['Gazebo/Monza lap', 'Track/Monza lap']
        for name in self.names:
            folder = self.root / name
            folder.mkdir(parents=True)
            (folder / 'metadata.yaml').touch()

    def test_direct_paths_work_without_a_terminal(self):
        with patch.object(sys.stdin, 'isatty', return_value=False):
            for name in self.names:
                self.assertEqual(select_bag(name, self.root), self.root / name)
                self.assertEqual(select_bag(self.root / name, self.root), self.root / name)
            with self.assertRaisesRegex(ValueError, 'atd replay BAG'):
                select_bag(None, self.root)
            with self.assertRaisesRegex(ValueError, 'metadata.yaml'):
                select_bag('missing', self.root)

    def test_fzf_returns_a_parent_qualified_path_or_cancels(self):
        name = 'Track/実験\t12\r\nlap'
        (self.root / name).mkdir()
        (self.root / name / 'metadata.yaml').touch()
        with patch.object(sys.stdin, 'isatty', return_value=True), \
                patch('shutil.which', return_value='fzf'), patch('subprocess.run') as run:
            rows = [f'{i:2d}) {choice}' for i, choice in enumerate([*self.names, name], 1)]
            run.return_value = SimpleNamespace(returncode=0, stdout=os.fsencode(rows[-1] + '\0'))
            self.assertEqual(select_bag(None, self.root), self.root / name)
            self.assertEqual(os.fsdecode(run.call_args.kwargs['input']).split('\0'), rows)
            run.return_value = SimpleNamespace(returncode=130, stdout='')
            self.assertIsNone(select_bag(None, self.root))

    def test_numbered_menu_shows_parents_and_validates_selection(self):
        with patch.object(sys.stdin, 'isatty', return_value=True), patch('shutil.which', return_value=None), \
                patch('builtins.input', side_effect=['2', '', '0']), redirect_stdout(StringIO()) as output:
            self.assertEqual(select_bag(None, self.root), self.root / self.names[1])
            for name in self.names:
                self.assertIn(name, output.getvalue())
            self.assertIsNone(select_bag(None, self.root))
            with self.assertRaisesRegex(ValueError, '番号'):
                select_bag(None, self.root)

    def test_legacy_gazebo_menu_displays_recorded_settings_and_preserves_paths(self):
        run_id = '20261121T125125Z-bag-shm-tocxLI'
        name = f'gazebo-monza-{run_id}'
        folder = self.root / 'archive with space' / name
        folder.mkdir(parents=True)
        (folder / 'metadata.yaml').touch()
        (folder / 'record.mcap').write_bytes(b'mock')
        results = self.root / 'results'
        directory = results / 'runs/gazebo_monza' / run_id
        scene = directory / 'scene/scene.json'
        scene.parent.mkdir(parents=True)
        scene.write_text(json.dumps({'camera': {'width': 1280, 'height': 720, 'rate_hz': 60}}))
        report = dict(mode='bag', status='complete', circuit='monza', scene='scene/scene.json',
                      bag_path=f'/data/record/rosbags/{name}', bag_audit={'file_bytes': {'record.mcap': 4}})
        report_file = directory / 'run.json'
        for fields, sensor_label in [
                ({}, '1280x720  60 Hz  IMU 不明'),
                ({'imu_hz': 0}, '1280x720  60 Hz  IMU OFF'),
                ({'geometry': [848, 480], 'camera_hz': 90, 'imu_hz': 400}, '848x480  90 Hz  IMU 400 Hz'),
                ({'bag_path': 'different'}, 'センサー設定不明')]:
            with self.subTest(fields=fields):
                report_file.write_text(json.dumps({**report, **fields}))
                def choose(_cmd, *, input, **_):
                    rows = os.fsdecode(input).split('\0')
                    row, = [value for value in rows if 'archive with space/monza' in value]
                    self.assertIn('2026-11-21 21:51:25 JST', row)
                    self.assertIn(sensor_label, row)
                    return SimpleNamespace(returncode=0, stdout=os.fsencode(row + '\0'))
                with patch.object(sys.stdin, 'isatty', return_value=True), \
                        patch('shutil.which', return_value='fzf'), patch('subprocess.run', side_effect=choose):
                    self.assertEqual(select_bag(None, self.root, results_root=results), folder)

    def test_sensor_only_bag_menu_uses_matching_run_or_portable_course(self):
        name = 'gazebo-monza-2026-11-21_22-24-38_640x480-30Hz_imu-400Hz'
        bag = self.root / name
        bag.mkdir()
        (bag / 'metadata.yaml').write_text('metadata')
        (bag / 'image.mcap').write_bytes(b'data')
        results = self.root / 'results'
        directory = results / 'runs/gazebo_monza' / name
        directory.mkdir(parents=True)
        report = dict(mode='bag', status='complete', circuit='monza', scene='scene/scene.json',
                      bag_path=f'/data/record/rosbags/{name}', bag_audit={'file_bytes': {'image.mcap': 4}},
                      laps_requested=3, speed_mps=2.413)
        log = directory / 'run.json'
        log.write_text(json.dumps(report))

        def check(label):
            with patch.object(sys.stdin, 'isatty', return_value=True), patch('shutil.which', return_value=None), \
                    patch('builtins.input', return_value='3'), redirect_stdout(StringIO()) as menu:
                self.assertEqual(select_bag(None, self.root, results_root=results), bag)
                self.assertIn(f'{name}  {label}', menu.getvalue())

        check('3周  2.413 m/s')
        log.unlink()
        check('周回数不明  速度不明')
        trace = self.root / 'trace.jsonl'
        trace.write_text('{}\n')
        store_ground_truth(bag, trace, {'image.mcap': 4}, course=dict(
            circuit='monza', laps=2, lap_length_m=579.2, lap_duration_s=115.84, start_ns=1))
        check('2周  5 m/s')
        (bag / 'metadata.yaml').write_text('別の記録')
        check('周回数不明  速度不明')


class ReplayInputValidationTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.bag = Path(temporary.name)
        self.topics = {'/tf_static': 'tf2_msgs/msg/TFMessage'}
        for side in (1, 2):
            self.topics[f'/camera/camera/infra{side}/image_rect_raw'] = 'sensor_msgs/msg/Image'
            self.topics[f'/camera/camera/infra{side}/camera_info'] = 'sensor_msgs/msg/CameraInfo'
        self.reader = Mock()
        mocks = {
            'rosbag2_py': SimpleNamespace(SequentialReader=lambda: self.reader,
                                          StorageOptions=SimpleNamespace, StorageFilter=SimpleNamespace,
                                          ConverterOptions=lambda *_: None),
            'rclpy.serialization': SimpleNamespace(deserialize_message=lambda raw, _: raw),
            'tf2_msgs.msg': SimpleNamespace(TFMessage=object),
            'sensor_msgs.msg': SimpleNamespace(Imu=object),
        }
        modules = patch.dict(sys.modules, mocks)
        modules.start()
        self.addCleanup(modules.stop)

    def write_metadata(self, empty=None):
        rows = [dict(topic_metadata=dict(name=name, type=kind), message_count=0 if name == empty else 4)
                for name, kind in self.topics.items()]
        (self.bag / 'metadata.yaml').write_text(json.dumps({
            'rosbag2_bagfile_information': dict(storage_identifier='mcap', topics_with_message_count=rows),
        }))

    def set_static_frames(self, infrared_frames):
        edges = [('base_link', 'camera_link'), *(('camera_link', frame) for frame in infrared_frames)]
        transforms = [SimpleNamespace(header=SimpleNamespace(frame_id=parent), child_frame_id=child)
                      for parent, child in edges]
        self.reader.has_next.side_effect = [True, False]
        self.reader.read_next.return_value = ('/tf_static', SimpleNamespace(transforms=transforms), 0)

    def test_requires_correct_nonempty_stereo_and_static_tf_topics(self):
        for name in self.topics:
            with self.subTest(name=name):
                self.write_metadata(empty=name)
                with self.assertRaisesRegex(ValueError, name):
                    validate_bag(self.bag)
        self.topics['/camera/camera/infra2/image_rect_raw'] = 'sensor_msgs/msg/CompressedImage'
        self.write_metadata()
        with self.assertRaisesRegex(ValueError, 'infra2/image_rect_raw'):
            validate_bag(self.bag)
        self.reader.open.assert_not_called()

    def test_reads_only_tf_and_checks_both_camera_extrinsics(self):
        self.write_metadata()
        frames = ('camera_infra1_optical_frame', 'camera_infra2_optical_frame')
        self.set_static_frames(frames)
        validate_bag(self.bag)
        self.assertEqual(self.reader.set_filter.call_args.args[0].topics, ['/tf_static'])
        self.set_static_frames(frames[:1])
        with self.assertRaisesRegex(ValueError, 'base_link to camera_infra2_optical_frame'):
            validate_bag(self.bag)

    def test_vio_reads_sensor_time_and_requires_imu_extrinsics(self):
        self.write_metadata()
        with self.assertRaisesRegex(ValueError, '統合 IMU'):
            validate_bag(self.bag, vio=True)
        self.topics[IMU_TOPIC] = 'sensor_msgs/msg/Imu'
        self.write_metadata()
        imu_frame = 'camera_gyro_optical_frame'
        for include_imu_tf in (True, False):
            frames = ['camera_infra1_optical_frame', 'camera_infra2_optical_frame']
            self.set_static_frames(frames + ([imu_frame] if include_imu_tf else []))
            tf = self.reader.read_next.return_value
            self.reader.has_next.side_effect = [True] * 4 + [False, True, False]
            samples = [(IMU_TOPIC, SimpleNamespace(header=SimpleNamespace(frame_id=imu_frame,
                        stamp=SimpleNamespace(sec=1, nanosec=i * 2_500_000))), 0) for i in range(4)]
            self.reader.read_next.side_effect = [*samples, tf]
            if include_imu_tf:
                self.assertEqual(validate_bag(self.bag, vio=True), ImuProfile(imu_frame, 400.0))
            else:
                with self.assertRaisesRegex(ValueError, 'Missing static TF.*' + imu_frame):
                    validate_bag(self.bag, vio=True)

    def test_rgbd_requires_recorded_depth_with_matching_geometry_and_time(self):
        self.write_metadata()
        self.set_static_frames(INFRA_FRAMES)
        tf = self.reader.read_next.return_value
        buffer = Mock()
        transform = SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=0.),
                                    rotation=SimpleNamespace(x=0., y=0., z=0., w=1.))
        buffer.lookup_transform.return_value = SimpleNamespace(transform=transform)
        modules = {'rclpy.time': SimpleNamespace(Time=object),
                   'tf2_ros': SimpleNamespace(Buffer=lambda: buffer, TransformException=RuntimeError),
                   'sensor_msgs.msg': SimpleNamespace(CameraInfo=object(), Image=object())}

        def image(frame, offset=0, encoding='mono8'):
            header = SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=1, nanosec=offset))
            return SimpleNamespace(width=640, height=480, header=header, encoding=encoding)

        with patch.dict(sys.modules, modules):
            with self.assertRaisesRegex(ValueError, DEPTH_TOPIC):
                validate_bag(self.bag, rgbd=True)
            self.topics.update({DEPTH_TOPIC: 'sensor_msgs/msg/Image', DEPTH_INFO: 'sensor_msgs/msg/CameraInfo'})
            self.write_metadata()
            left_info, depth_info = image(INFRA_FRAMES[0]), image(DEPTH_FRAME)
            left_info.p = depth_info.p = [400., 0., 320., 0., 0., 400., 240., 0., 0., 0., 1., 0.]
            depth_image = image(DEPTH_FRAME, encoding='16UC1')
            samples = [tf, (STEREO_WORKFLOW['left_info'], left_info, 0), (DEPTH_INFO, depth_info, 0),
                       (STEREO_WORKFLOW['left_image'], image(INFRA_FRAMES[0]), 0),
                       (STEREO_WORKFLOW['right_image'], image(INFRA_FRAMES[1]), 0), (DEPTH_TOPIC, depth_image, 0)]

            def validate():
                self.reader.has_next.side_effect = [True, False, *([True] * len(samples)), False]
                self.reader.read_next.side_effect = [tf, *samples]
                return validate_bag(self.bag, rgbd=True)

            self.assertIsNone(validate())
            with patch.object(depth_image, 'encoding', '32FC1'), self.assertRaisesRegex(ValueError, '画像形式'):
                validate()
            with patch.object(depth_info, 'width', 848), self.assertRaisesRegex(ValueError, '画素対応'):
                validate()
            with patch.object(transform.translation, 'x', .02), self.assertRaisesRegex(ValueError, '光学座標系'):
                validate()
            with patch.object(depth_image.header.stamp, 'nanosec', 8_000_000), self.assertRaisesRegex(ValueError, '同期'):
                validate()
