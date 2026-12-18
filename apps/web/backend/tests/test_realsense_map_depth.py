import json
import math
import struct
from types import SimpleNamespace as NS

import numpy as np
import pytest

from atd_processing import realsense_map_depth as recorded


P = (200., 0., 1., 0., 0., 200., 1., 0., 0., 0., 1., 0.)
CAMERA = ('camera_depth_optical_frame', 2, 1, P)


def image(stamp_ns, data, encoding='16UC1', bigendian=0):
    sec, nanosec = divmod(stamp_ns, 1_000_000_000)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=nanosec), frame_id=CAMERA[0]), width=2, height=1,
              encoding=encoding, is_bigendian=bigendian, step=len(data), data=data)


def z_rotation(values):
    if values.shape == (3, 3):
        return np.array([[0.], [0.], [math.atan2(values[1, 0], values[0, 0])]]), None
    angle = values[2]
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), None


def test_native_depth_loads_16bit_millimetres_and_32bit_metres():
    depth = recorded.depth_mm(image(1, struct.pack('>HHxx', 1200, 3000), bigendian=1), CAMERA)
    assert depth.dtype == np.uint16 and depth.flags.c_contiguous
    np.testing.assert_array_equal(depth, [[1200, 3000]])
    np.testing.assert_array_equal(recorded.depth_mm(image(1, struct.pack('<ff', 1.25, math.nan), '32FC1'),
                                                   CAMERA), [[1250, 0]])
    with pytest.raises(ValueError, match='CameraInfo'):
        recorded.depth_mm(image(1, b'1234'), ('unknown', *CAMERA[1:]))


def test_fuser_input_uses_depth_intrinsics_and_composes_saved_pose(tmp_path):
    pose = {'axis_angle': {'z': 1., 'angle_degrees': 90.}, 'translation': {'x': 2.}}
    sensor = {'sensor_name': 'realsense_left', 'sensor_to_vehicle_transform': pose}
    path = tmp_path / 'original.json'
    path.write_text(json.dumps({
        'camera_params_id_to_camera_params': {'0': {'sensor_meta_data': sensor}},
        'keyframes_metadata': [{'timestamp_microseconds': str(time), 'camera_to_world': pose}
                               for time in (1_000_000, 2_000_000)],
    }))
    rgb, depth = tmp_path / 'rectified', tmp_path / 'depth'
    rgb.mkdir()
    depth.mkdir()
    saved = {}

    def write(filename, value):
        saved[filename] = value.copy()
        return True

    depth_to_left = np.eye(4)
    depth_to_left[0, 3] = .05
    captures = [image(stamp, struct.pack('<HH', value, 0)) for stamp, value in (
        (997_000_000, 1500), (1_001_000_000, 2300), (2_030_000_000, 990))]
    report = recorded.stage_depth(recorded.read_keyframes(path), captures, {0: CAMERA},
                                  lambda _: depth_to_left, rgb, depth, imwrite=write, rodrigues=z_rotation)
    assert report == {'keyframes': 2, 'matched_keyframes': 1, 'max_timestamp_offset_ms': 1.}
    dataset = json.loads((rgb / 'frames_meta.json').read_text())
    frame, = dataset['keyframes_metadata']
    assert frame['camera_to_world']['translation'] == pytest.approx({'x': 2., 'y': .05, 'z': 0.})
    calibration = dataset['camera_params_id_to_camera_params'][frame['camera_params_id']]['calibration_parameters']
    assert calibration == {'image_width': 2, 'image_height': 1, 'projection_matrix': {'data': list(P)}}
    np.testing.assert_array_equal(saved[str(depth / frame['image_name'])], [[2300, 0]])
    assert saved[str(rgb / frame['image_name'])].shape == (1, 2, 3)


def run_independent(tmp_path, selection, poses, times, empty_at=None):
    """Use only Yaw in the fixture so cv2 is not a test dependency."""
    sensor = {'sensor_name': 'realsense_left', 'sensor_to_vehicle_transform': {'translation': {'x': .2}}}
    # The saved color keyframe is deliberately far from all the selected timestamps.
    frames = [(9_000_000_000, {'translation': {'x': 99.}}, sensor)]
    rgb, depth = tmp_path / 'rectified', tmp_path / 'depth'
    rgb.mkdir()
    depth.mkdir()
    tf = np.eye(4)
    tf[0, 3] = .05
    captures = [image(t, struct.pack('<HH', 0 if t == empty_at else 1000, 0)) for t in times]
    report = recorded.stage_depth(frames, captures, {999_000_000: CAMERA}, lambda _: tf,
                                  rgb, depth, imwrite=lambda *_: True, rodrigues=z_rotation,
                                  selection=selection, trajectory=poses)
    return report, json.loads((rgb / 'frames_meta.json').read_text())


@pytest.mark.parametrize(('selection', 'selected'), [
    ('motion_10cm_5deg', [0, 3, 5]),
    ('motion_5cm_2deg', [0, 2, 3, 4, 5]),
    ('all', [0, 1, 2, 3, 4, 5]),
])
def test_independent_uses_last_accepted_planar_motion_or_wrapped_yaw(tmp_path, selection, selected):
    stamps = [1_000_000_000 + i * 10_000_000 for i in range(6)]
    poses = []
    for i, (x, yaw) in enumerate([(0, 179.5), (.02, -179.5), (.051, -179.5), (.102, -179.5),
                                  (.103, -177.), (.104, -174.)]):
        a = math.radians(yaw) / 2
        # Height change alone must never trigger the planar motion threshold.
        poses.append(recorded.rigid_matrix(x, 0., i, 0., 0., math.sin(a), math.cos(a)))
    report, data = run_independent(tmp_path, selection, (stamps, poses), stamps)
    assert report == dict(selection=selection, keyframes=6, matched_keyframes=len(selected),
                          interpolated=0, max_timestamp_offset_ms=0.)
    assert [int(r['timestamp_microseconds']) for r in data['keyframes_metadata']] == [
        stamps[i] // 1000 for i in selected]


def test_depth_uses_optimized_trajectory_at_capture_time_and_limits_interpolation(tmp_path):
    path = tmp_path / 'poses.tum'
    path.write_text('# timestamp X Y Z qx qy qz qw\n'
                    '1797408118.000000001 1 0 0 0 0 0 1\n'
                    '1797408118.060000001 3 0 0 0 0 1 0\n'
                    '1797408118.120000002 4 0 0 0 0 1 0\n')
    trajectory = recorded.read_trajectory(path)
    start = 1797408118000000001
    assert trajectory[0] == [start, start+60_000_000, start+120_000_001]
    times = [start-1, start, start+30_000_000, start+90_000_000, start+120_000_002]
    report, data = run_independent(tmp_path, 'all', trajectory, times)
    assert report == dict(selection='all', keyframes=5, matched_keyframes=2, interpolated=1,
                          max_timestamp_offset_ms=30.)
    initial, middle = data['keyframes_metadata']
    assert initial['camera_to_world']['translation']['x'] == pytest.approx(1.25)
    assert middle['camera_to_world']['translation'] == pytest.approx({'x': 2., 'y': .25, 'z': 0.})
    assert middle['camera_to_world']['axis_angle']['angle_degrees'] == pytest.approx(90.)


def test_motion_threshold_ignores_empty_images_and_avoids_duplicate_times(tmp_path):
    times = [1_010_000_000, 1_020_000_000, 1_030_000_000]
    poses = [recorded.rigid_matrix(x, 0., 0., 0., 0., 0., 1.) for x in (0., .10, .11)]
    report, _ = run_independent(tmp_path, 'motion_10cm_5deg', (times, poses), [*times, times[-1]],
                                empty_at=times[1])
    assert report['matched_keyframes'] == 2


@pytest.mark.parametrize('line', [
    '', '1.00 0 0 0 0 0 0 0', '1.00 nan 0 0 0 0 0 1',
    '1.0 0 0 0 0 0 0 1\n1.0 1 0 0 0 0 0 1', '1.1234567891 1 0 0 0 0 0 1',
])
def test_reject_invalid_trajectory(tmp_path, line):
    path = tmp_path / 'poses.tum'
    path.write_text(line)
    with pytest.raises(ValueError):
        recorded.read_trajectory(path)
