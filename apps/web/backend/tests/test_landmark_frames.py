import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from atd_processing import landmark_frames as frames
from atd_processing.realsense_map_depth import read_keyframes


@pytest.fixture
def recording(tmp_path, monkeypatch):
    root = tmp_path / 'nvidia'
    raw = root / '.landmark_frames'
    raw.mkdir(parents=True)
    (root / 'poses').mkdir()
    (raw / 'rig.csv').write_text(
        'side,width,height,fx,fy,cx,cy,baseline_m,x,y,z,qx,qy,qz,qw\n'
        'left,3,2,2,2,1,1,0.09,0.1855,0,0.087,0.5,-0.5,0.5,-0.5\n'
        'right,3,2,2,2,1,1,0.09,0.1855,-0.09,0.087,0.5,-0.5,0.5,-0.5\n')
    (raw / 'stamps.csv').write_text(
        'left_ns,right_ns\n1797408036198072510,1797408036198072560\n1797408036220294732,1797408036220294782\n')
    (raw / 'stereo.mono8').write_bytes(bytes(range(24)))
    (root / 'gyro_loops.csv').write_text(
        'stamp_ns,keyframe\n1797408036198072510,1\n1797408036209183621,0\n1797408036220294732,1\n')
    (root / 'poses/keyframe_pose_optimized.tum').write_text(
        '1797408036.198072510 0 0 0 0 0 0 1\n'
        '1797408036.209183621 0.1 0 0 0 0 0 1\n'
        '1797408036.220294732 1 2 0 0 0 0.7071067811865476 0.7071067811865476\n')

    # Web のテスト環境には cv2 がないため、画素と姿勢変換の入力を直接検査する。
    rotations = []
    def rodrigues(matrix):
        rotations.append(matrix.copy())
        return np.zeros(3), None

    cv = SimpleNamespace(Rodrigues=rodrigues, COLOR_GRAY2BGR=8,
                         cvtColor=lambda gray, _: np.repeat(gray[:, :, None], 3, axis=2),
                         imwrite=lambda path, bgr: Path(path).write_bytes(bgr.tobytes()))
    monkeypatch.setitem(sys.modules, 'cv2', cv)
    return root, raw, rotations, cv


def test_keyframe_images_pose_time_and_relocation(recording):
    root, raw, rotations, _ = recording
    assert frames.prepare(root, '/rosbags/session') == dict(
        keyframe_pairs=2, images=4, poses=3, selection='slam_keyframes', max_stereo_skew_ns=50)
    assert not raw.exists()
    root = root.rename(root.parent / 'published')
    path = root / 'map_frames/rectified/frames_meta.json'
    metadata = json.loads(path.read_text())
    assert metadata['initial_pose_type'] == 'EGO_MOTION'
    assert metadata['camera_params_id_to_session_name'] == {'0': 'session', '1': 'session'}
    assert metadata['stereo_pair'] == [dict(right_camera_param_id='1', baseline_meters=.09)]
    for i, camera in metadata['camera_params_id_to_camera_params'].items():
        assert camera['sensor_meta_data']['frequency'] == 90
        assert camera['sensor_meta_data']['sensor_name'] == ('realsense_left' if i == '0' else 'realsense_right')
        assert camera['calibration_parameters']['projection_matrix']['data'] == [2, 0, 1, 0, 0, 2, 1, 0, 0, 0, 1, 0]
    records = metadata['keyframes_metadata']
    assert [r['synced_sample_id'] for r in records] == ['1', '1', '2', '2']
    assert [r['camera_params_id'] for r in records] == ['0', '1', '0', '1']
    assert len({r['id'] for r in records}) == 4
    for i, (row, stamp) in enumerate(zip(records, (1797408036198072510, 1797408036198072560,
                                               1797408036220294732, 1797408036220294782))):
        image = Path(row['image_name'])
        assert image.stem == str(stamp) and not image.is_absolute() and '..' not in image.parts
        assert row['timestamp_microseconds'] == str(stamp // 1000)
        assert (path.parent / image).read_bytes() == bytes(np.repeat(np.arange(6*i, 6*i+6, dtype=np.uint8), 3))
    for item, x in zip(records[-2:], (1, 1.09)):
        assert item['camera_to_world']['translation'] == pytest.approx(dict(x=x, y=2.1855, z=.087))
    np.testing.assert_allclose(rotations[-1], [[1, 0, 0], [0, 0, 1], [0, -1, 0]], atol=1e-12)
    assert [r[0] for r in read_keyframes(path)] == [1797408036198072000, 1797408036220294000]


@pytest.mark.parametrize('cause', ['skew', 'ns', 'pose', 'baseline', 'pixels', 'jpeg', 'existing'])
def test_bad_inputs_never_publish_or_destroy_pixels(recording, cause):
    root, raw, _, cv = recording
    if cause == 'skew':
        path = raw / 'stamps.csv'
        path.write_text(path.read_text().replace('1797408036198072560', '1797408036199072510'))
    elif cause == 'ns':
        path = root / 'poses/keyframe_pose_optimized.tum'
        path.write_text(path.read_text().replace('.220294732', '.220294733'))
    elif cause == 'pose':
        path = root / 'poses/keyframe_pose_optimized.tum'
        path.write_text(path.read_text().replace('1 2 0', 'nan 2 0'))
    elif cause == 'baseline':
        path = raw / 'rig.csv'
        path.write_text(path.read_text().replace('-0.09', '0.09'))
    elif cause == 'pixels':
        (raw / 'stereo.mono8').write_bytes(b'bad')
    elif cause == 'jpeg':
        cv.imwrite = lambda *_: False
    elif cause == 'existing':
        (root / 'map_frames').write_bytes(b'previous')
    with pytest.raises(ValueError):
        frames.prepare(root)
    assert (raw / 'stereo.mono8').is_file()
    if cause == 'existing':
        assert (root / 'map_frames').read_bytes() == b'previous'
    else:
        assert not (root / 'map_frames').exists()
    assert not list(root.glob('.frames-*'))
