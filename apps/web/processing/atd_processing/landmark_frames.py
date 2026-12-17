"""Gyro Z の SLAM キーフレームを ROS 座標の VGL・Nvblox 用画像と姿勢に変換する。"""
import argparse
import csv
import json
import math
from pathlib import Path
import tempfile

import numpy as np

if __package__:
    from .realsense_map_depth import rigid_matrix, _pose_json
else:
    from realsense_map_depth import rigid_matrix, _pose_json


def _file(root, name):
    path = root
    for part in Path(name).parts:
        path = path / part
        if path.is_symlink():
            raise ValueError('キーフレーム入力に symlink は使用できません')
    if not path.is_file() or not path.stat().st_size:
        raise ValueError(f'{name} が空または見つかりません')
    return path


def _matrix(values):
    if len(values) != 7 or not all(map(math.isfinite, values)):
        raise ValueError('姿勢の並進または回転が不正です')
    q = np.asarray(values[3:])
    norm = np.linalg.norm(q)
    if abs(norm - 1.) > 1e-4:
        raise ValueError('姿勢の四元数のノルムが不正です')
    return rigid_matrix(*values[:3], *(q / norm))


def _rig(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if [r['side'] for r in rows] != ['left', 'right']:
        raise ValueError('左右カメラの設定が必要です')
    left, right = rows
    if any(left[k] != right[k] for k in ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'baseline_m')):
        raise ValueError('左右の平行化済みカメラ設定が一致しません')
    w, h = int(left['width']), int(left['height'])
    fx, fy, cx, cy, baseline = (float(left[k]) for k in ('fx', 'fy', 'cx', 'cy', 'baseline_m'))
    if min(w, h, fx, fy, baseline) <= 0 or not all(map(math.isfinite, (fx, fy, cx, cy, baseline))):
        raise ValueError('カメラの内部パラメータが不正です')
    transforms = [_matrix([float(r[k]) for k in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]) for r in rows]
    expected = np.eye(4)
    expected[0, 3] = baseline
    if not np.allclose(transforms[0] @ expected, transforms[1], atol=1e-5, rtol=0):
        raise ValueError('左右光学フレームの外部パラメータと基線長が一致しません')
    # 平行化済みの光学フレーム。各カメラの投影行列は自身の原点基準とし、
    # 基線は stereo_pair と左右の外部パラメータで表す（公式 map_frames と同じ）。
    calibration = dict(image_width=w, image_height=h,
        camera_matrix=dict(row_count=3, column_count=3, data=[fx, 0, cx, 0, fy, cy, 0, 0, 1]),
        distortion_coefficients=dict(row_count=1, column_count=5, data=[0]*5),
        rectification_matrix=dict(row_count=3, column_count=3, data=[1, 0, 0, 0, 1, 0, 0, 0, 1]),
        projection_matrix=dict(row_count=3, column_count=4, data=[fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0]))
    return calibration, transforms, baseline


def _poses(root, raw):
    with _file(root, 'gyro_loops.csv').open(newline='') as stream:
        rows = [(int(r['stamp_ns']), int(r['keyframe'])) for r in csv.DictReader(stream)]
    times = [stamp for stamp, _ in rows]
    if (len(times) < 2 or times[0] <= 0 or any(a >= b for a, b in zip(times, times[1:]))
            or any(key not in (0, 1) for _, key in rows)):
        raise ValueError('SLAM の画像時刻またはキーフレーム情報が不正です')
    frequency = round(1e9 / float(np.median(np.diff(times))))
    with _file(raw, 'stamps.csv').open(newline='') as stream:
        stamps = [(int(r['left_ns']), int(r['right_ns'])) for r in csv.DictReader(stream)]
    if (not stamps or [left for left, _ in stamps] != [stamp for stamp, key in rows if key]
            or any(right <= 0 or abs(left - right) >= 1_000_000 for left, right in stamps)
            or any(a[1] >= b[1] for a, b in zip(stamps, stamps[1:]))):
        raise ValueError('保存した左右画像と SLAM キーフレームの時刻が一致しません')
    poses = {}
    with _file(root, 'poses/keyframe_pose_optimized.tum').open() as stream:
        for line in stream:
            stamp, *values = line.split()
            sec, _, ns = stamp.partition('.')
            if not sec.isdigit() or len(ns) != 9 or not ns.isdigit():
                raise ValueError('SLAM 軌跡にはナノ秒までの正確な時刻が必要です')
            time = int(sec) * 1_000_000_000 + int(ns)
            if time in poses or len(poses) >= len(times) or time != times[len(poses)]:
                raise ValueError('SLAM 軌跡と画像の時刻が一致しません')
            poses[time] = _matrix(list(map(float, values)))
    if len(poses) != len(times):
        raise ValueError('SLAM 軌跡に画像時刻の欠落があります')
    return stamps, poses, frequency


def prepare(root, bag=None):
    # ROS コンテナの system Python で実行する。Web 環境に OpenCV を追加しない。
    import cv2

    root = Path(root)
    raw = root / '.landmark_frames'
    target = root / 'map_frames'
    if target.is_symlink() or target.exists() or raw.is_symlink() or not raw.is_dir():
        raise ValueError('空の出力先と保存キーフレームの作業ディレクトリが必要です')
    calibration, transforms, baseline = _rig(_file(raw, 'rig.csv'))
    stamps, trajectory, frequency = _poses(root, raw)
    pixels = _file(raw, 'stereo.mono8')
    w, h = calibration['image_width'], calibration['image_height']
    if pixels.stat().st_size != 2 * len(stamps) * w * h:
        raise ValueError('左右キーフレームの画素数が一致しません')
    names = ['realsense_left', 'realsense_right']
    metadata = dict(keyframes_metadata=[], initial_pose_type='EGO_MOTION',
                    camera_params_id_to_camera_params={},
                    stereo_pair=[dict(right_camera_param_id='1', baseline_meters=baseline)])
    if bag:
        metadata['camera_params_id_to_session_name'] = {str(i): Path(bag).name for i in range(2)}
    with tempfile.TemporaryDirectory(dir=root, prefix='.frames-') as temp:
        stage = Path(temp) / 'map_frames'
        rectified = stage / 'rectified'
        for index, name in enumerate(names):
            (rectified / name).mkdir(parents=True)
            sensor = dict(sensor_id=index, sensor_name=name, sensor_type='CAMERA', frequency=frequency,
                          sensor_to_vehicle_transform=_pose_json(transforms[index], cv2.Rodrigues))
            metadata['camera_params_id_to_camera_params'][str(index)] = dict(
                sensor_meta_data=sensor, calibration_parameters=calibration)
        frames = metadata['keyframes_metadata']
        with pixels.open('rb') as stream:
            for sample, pair in enumerate(stamps, start=1):
                # VO と同じ左画像時刻の rig 姿勢で左右を扱い、各画像の実時刻も保持。
                world_from_base = trajectory[pair[0]]
                for index, stamp in enumerate(pair):
                    mono = np.frombuffer(stream.read(w*h), np.uint8).reshape(h, w)
                    image = cv2.cvtColor(mono, cv2.COLOR_GRAY2BGR)
                    relative = f'{names[index]}/{stamp}.jpg'
                    if not cv2.imwrite(str(rectified / relative), image):
                        raise ValueError(f'{relative} を保存できません')
                    _file(rectified, relative)
                    frames.append(dict(id=str(len(frames) + 1), camera_params_id=str(index),
                        synced_sample_id=str(sample), image_name=relative, timestamp_microseconds=str(stamp // 1000),
                        camera_to_world=_pose_json(world_from_base @ transforms[index], cv2.Rodrigues)))
        (rectified / 'frames_meta.json').write_text(json.dumps(metadata, allow_nan=False), encoding='utf-8')
        stage.rename(target)
    # この処理専用の一時ファイルだけを、画像とメタデータの保存完了後に削除。
    for name in ('rig.csv', 'stamps.csv', 'stereo.mono8'):
        (raw / name).unlink()
    raw.rmdir()
    return dict(keyframe_pairs=len(stamps), images=len(frames), poses=len(trajectory),
                selection='slam_keyframes', max_stereo_skew_ns=max(abs(l-r) for l, r in stamps))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('nvidia', type=Path)
    parser.add_argument('bag', type=Path, nargs='?', help='生成元 bag のディレクトリ名をセッション名に使う')
    args = parser.parse_args()
    print(json.dumps(prepare(args.nvidia, args.bag)))
