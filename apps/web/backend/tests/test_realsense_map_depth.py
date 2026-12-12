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
