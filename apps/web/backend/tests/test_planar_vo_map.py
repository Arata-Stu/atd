import json
import math
import sys
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from atd_processing import planar_vo_map as mapping


def test_track_skips_initialization_and_keeps_exact_ns(tmp_path):
    path = tmp_path / 'gyro.csv'
    path.write_text('stamp_ns,status,x,y,yaw\n1797408037566373534,initializing,,,\n'
                    '1797408037566373535,ok,2,-3,1.2\n')
    stats = {'ok': 1, 'lost': 0, 'initializing': 1, 'frames': 2}
    assert mapping.read_track(path, stats) == {1797408037566373535: (2., -3., 1.2)}
    with np.testing.assert_raises_regex(ValueError, 'summary.json'):
        mapping.read_track(path, dict(stats, ok=2))
    with np.testing.assert_raises_regex(ValueError, 'summary.json'):
        mapping.read_track(path, dict(stats, initializing=0))


def test_track_rejects_discontinuous_or_invalid_poses(tmp_path):
    path = tmp_path / 'visual.csv'
    for row, error in [('9,ok,0,0,0', '逆行'), ('10,ok,0,0,0', '重複'),
                       ('11,lost,,,', '追跡喪失'), ('11,initializing,,,', '再初期化'),
                       ('11,ok,0,0,nan', '非有限値')]:
        path.write_text('stamp_ns,status,x,y,yaw\n10,ok,0,0,0\n' + row + '\n')
        with np.testing.assert_raises_regex(ValueError, error):
            mapping.read_track(path, {'ok': 2, 'lost': 0})


def test_keyframes_select_only_exact_left_timestamps_from_same_bag(tmp_path):
    (tmp_path / 'mapping.json').write_text(json.dumps({'source': {'metadata_sha256': 'same'}}))
    meta = tmp_path / 'nvidia/map_frames/rectified/frames_meta.json'
    meta.parent.mkdir(parents=True)
    cameras = {str(i): {'sensor_meta_data': {'sensor_name': 'realsense_' + side}}
               for i, side in enumerate(('left', 'right'))}
    # 最後の左画像と軌跡の差は 1 ns。マイクロ秒に丸めると誤って一致する。
    frames = [{'camera_params_id': i, 'image_name': f'{ns}.png', 'timestamp_microseconds': str(ns // 1000)}
              for i, ns in [(0, 1234), (1, 2345), (0, 3456)]]
    data = {'camera_params_id_to_camera_params': cameras, 'keyframes_metadata': frames}
    meta.write_text(json.dumps(data))
    tracks = {mode: dict.fromkeys((1234, 2345, 3457)) for mode in ('visual', 'gyro')}
    stamps, source = mapping.select_stamps(tracks, tmp_path, 'same')
    assert stamps == {1234} and source['count'] == 2
    assert mapping.select_stamps(tracks, None, 'same') == ({1234, 2345, 3457}, None)
    with np.testing.assert_raises_regex(ValueError, 'bag'):
        mapping.select_stamps(tracks, tmp_path, 'different')
    frames.append(frames[0])
    meta.write_text(json.dumps(data))
    with np.testing.assert_raises_regex(ValueError, 'キーフレーム'):
        mapping.select_stamps(tracks, tmp_path, 'same')
    tracks['gyro'].pop(3457)
    with np.testing.assert_raises_regex(ValueError, '画像時刻'):
        mapping.select_stamps(tracks, None, 'same')


def test_fuser_composes_depth_extrinsics_but_tum_keeps_base_pose(tmp_path):
    work = tmp_path / 'stage'
    (work / 'images/rectified').mkdir(parents=True)
    dest = tmp_path / 'gyro'
    base_from_depth = np.array([[0., 0., 1., .2], [-1., 0., 0., 0.],
                                [0., -1., 0., .1], [0., 0., 0., 1.]])
    stamp = 1_000_000_123
    track = {stamp: (2., 3., math.pi / 2)}

    def rodrigues(rotation):
        np.testing.assert_allclose(rotation, [[1, 0, 0], [0, 0, 1], [0, -1, 0]], atol=1e-12)
        return np.array([[-math.pi / 2], [0.], [0.]]), None

    def export(mesh, pcd):
        pcd.write_bytes(b'pcd')
        return {}

    with (patch.dict(sys.modules, cv2=SimpleNamespace(Rodrigues=rodrigues)),
          patch.object(mapping.subprocess, 'run', return_value=SimpleNamespace(returncode=0)),
          patch.object(mapping, 'export_pointcloud', export)):
        mapping.fuse(work, dest, track, [stamp], base_from_depth, {}, 4.)
    frame, = json.loads((dest / 'frames_meta.json').read_text())['keyframes_metadata']
    assert frame['camera_to_world']['translation'] == {'x': 2., 'y': 3.2, 'z': .1}
    timestamp, *pose = (dest / 'base_link.tum').read_text().split()
    assert timestamp == '1.000000123'
    np.testing.assert_allclose(np.array(pose, float), [2, 3, 0, 0, 0, math.sqrt(.5), math.sqrt(.5)])


HEADER_6DOF = 'stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used,z,qx,qy,qz,qw\n'


def test_track_rejects_dof_mismatch_and_invalid_quaternion(tmp_path):
    path = tmp_path / 'visual.csv'
    stats = {'ok': 1, 'lost': 0, 'initializing': 0, 'frames': 1}
    for pose, message in [('0,1,0,0', '不足'), ('nan,1,0,0,0', '非有限値'),
                          ('0,0,0,0,0', 'ノルム'), ('0,0,0,0,1.01', 'ノルム'),
                          ('0,0,0,1,0', 'yaw')]:
        path.write_text(HEADER_6DOF + f'10,ok,1,2,0,1,,0,{pose}\n')
        with np.testing.assert_raises_regex(ValueError, message):
            mapping.read_track(path, stats, 6)
    for dof in (3, 4):
        with np.testing.assert_raises_regex(ValueError, '自由度'):
            mapping.read_track(path, stats, dof)
    path.write_text('stamp_ns,status,x,y,yaw\n10,ok,0,0,0\n')
    with np.testing.assert_raises_regex(ValueError, '自由度'):
        mapping.read_track(path, stats, 6)


def test_fuser_6dof_keeps_height_and_tilt_in_depth_and_tum(tmp_path):
    path = tmp_path / 'gyro.csv'
    stamp = 1_000_000_123
    # x 軸まわりに +90°。入力の四元数は丸め誤差を含む。
    path.write_text(HEADER_6DOF + '10,initializing,,,,1,,0,,,,,\n'
                    f'{stamp},ok,2,3,{math.tau},1,.001,1,.5,.707107,0,0,.707107\n')
    track = mapping.read_track(path, {'ok': 1, 'lost': 0, 'initializing': 1, 'frames': 2}, 6)
    work = tmp_path / 'stage'
    (work / 'images/rectified').mkdir(parents=True)
    dest = tmp_path / 'gyro'
    base_from_depth = np.array([[0., 0., 1., .2], [-1., 0., 0., .05],
                                [0., -1., 0., .1], [0., 0., 0., 1.]])

    def rodrigues(rotation):
        np.testing.assert_allclose(rotation, [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], atol=1e-12)
        return np.array([[0.], [math.pi / 2], [0.]]), None

    def export(mesh, pcd):
        assert mesh.name == 'mesh_before_adjustment.ply'
        pcd.write_bytes(b'pcd')
        return {}

    with (patch.dict(sys.modules, cv2=SimpleNamespace(Rodrigues=rodrigues)),
          patch.object(mapping.subprocess, 'run', return_value=SimpleNamespace(returncode=0)) as command,
          patch.object(mapping, 'export_pointcloud', export)):
        mapping.fuse(work, dest, track, [stamp], base_from_depth, {}, 4.)
    args = command.call_args.args[0]
    assert args[:4] == ['ros2', 'run', 'nvblox_ros', 'fuse_cusfm']
    assert '--workspace_bounds_min_height_m=-1.5' in args
    assert '--workspace_bounds_max_height_m=2.5' in args
    assert '--projective_integrator_max_integration_distance_m=4.0' in args
    assert f'--frames_meta_file={work}/gyro/map_frames/rectified/frames_meta.json' in args
    frame, = json.loads((dest / 'frames_meta.json').read_text())['keyframes_metadata']
    translation = frame['camera_to_world']['translation']
    np.testing.assert_allclose([translation[k] for k in 'xyz'], [2.2, 2.9, .55])
    timestamp, *pose = (dest / 'base_link.tum').read_text().split()
    assert timestamp == '1.000000123'
    np.testing.assert_allclose(np.array(pose, float), [2, 3, .5, math.sqrt(.5), 0, 0, math.sqrt(.5)], atol=1e-12,
                               rtol=1e-12)
