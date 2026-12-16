"""ATD Studio の校正計算。ROS / OpenCV は Notebook の別プロセスで使用する。"""
import argparse
import base64
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from .calibrate import MODES, board, collect, gray, read_bag, solve


def extract(path, mode):
    eyes = MODES[mode]
    info, sdk, frames = {}, {}, []

    def add(group, points):
        if len(frames) >= 120:
            raise ValueError('採用数が120組を超えました。短い撮影に分けてください')
        images, sharpness = {}, {}
        for eye, (_, msg) in group.items():
            scale = min(1., 400 / msg.width)
            image = gray(msg)
            sharpness[eye] = float(cv2.Laplacian(image, cv2.CV_32F).var())
            small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            images[eye] = base64.b64encode(cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 75])[1]).decode()
        frames.append(dict(images=images, sharpness=sharpness, synced=True,
                           stamps={k: str(m[0]) for k, m in group.items()},
                           points={k: pts.reshape(-1, 2).tolist() for k, pts in points.items()}))

    _, _, sizes, sampled = collect(read_bag(path, eyes, info, sdk), eyes, 12, add)
    if any(info.get(eye, {}).get('size') != list(sizes[eye]) for eye in eyes):
        raise ValueError('記録された CameraInfo を確認してください')
    return dict(mode=mode, info=info, sdk=sdk, frames=frames, sampled=sampled)


def reference_model(info, sdk):
    cameras, pairs = {}, {}
    for eye, c in info.items():
        if eye == 'color':
            if c['model'] not in ('plumb_bob', 'rational_polynomial'):
                continue
            k = np.reshape(c['K'], (3, 3))
            dist = c['D']
        else:
            # image_rect_raw の投影には整列後の P を使う。
            k = np.reshape(c['P'], (3, 4))[:, :3]
            dist = [0.] * 5
        if k[0, 0] <= 0 or k[1, 1] <= 0:
            continue
        cameras[eye] = dict(K=k.tolist(), D=dist, size=c['size'])
        if eye == 'infra1':
            continue
        params = sdk.get('cameras', {}).get(eye, {})
        if params.get('t_m') and params.get('R'):
            t, rot = params['t_m'], params['R']
        elif eye == 'infra2' and c['P'][3] and info['infra1']['P'][3] == 0:
            t, rot = [float(c['P'][3]/k[0, 0]), 0., 0.], np.eye(3).tolist()
        else:
            continue
        pairs[eye + '_from_infra1'] = dict(t_m=t, R=rot, baseline_m=float(np.linalg.norm(t)))
    return dict(cameras=cameras, pairs=pairs)


def evaluate(model, views, square):
    """Fit board poses to left corners, then predict the other cameras with fixed extrinsics."""
    cameras = model['cameras']
    if 'infra1' not in cameras:
        return None
    obj = board(square)
    left = cameras['infra1']
    errors, poses, projections = [], [], []
    for view in views:
        ok, rv, tv = cv2.solvePnP(obj, view['infra1'], np.float64(left['K']), np.float64(left['D']))
        if not ok or tv[2, 0] <= 0:
            raise ValueError('盤面姿勢を推定できません')
        rot = cv2.Rodrigues(rv)[0]
        poses.append(dict(yaw=float(np.degrees(np.arctan2(rot[0, 2], rot[2, 2]))),
                          pitch=float(np.degrees(np.arcsin(np.clip(-rot[1, 2], -1, 1)))),
                          distance_m=float(tv[2, 0])))
        residual, projected = {}, {}
        for eye, c in cameras.items():
            r, t = rot, tv
            if eye != 'infra1':
                pair = model['pairs'].get(eye + '_from_infra1')
                if not pair:
                    continue
                r = np.asarray(pair['R']) @ rot
                t = np.asarray(pair['R']) @ tv + np.asarray(pair['t_m']).reshape(3, 1)
            pts = cv2.projectPoints(obj, r, t, np.float64(c['K']), np.float64(c['D']))[0]
            residual[eye] = float(np.sqrt(np.mean(np.sum((pts-view[eye])**2, axis=-1))))
            projected[eye] = np.round(pts.reshape(-1, 2), 2).tolist()
        errors.append(residual)
        projections.append(projected)
    return dict(rms={eye: float(np.sqrt(np.mean([row[eye]**2 for row in errors]))) for eye in errors[0]},
                errors=errors, poses=poses, projections=projections)


def fit(data):
    eyes = MODES[data['mode']]
    info = data['info']
    sizes = {k: tuple(info[k]['size']) for k in eyes}
    views = [{key: np.float32(frame['points'][key]).reshape(54, 1, 2) for key in eyes}
             for frame in data['frames']]
    square = data['square']
    candidate = solve(views, sizes, square)
    original = reference_model(info, data['sdk'])
    models = {'candidate': candidate, 'original': original, **data.get('compare', {})}
    for name in ('initial', 'factory'):
        if name in data:
            baseline = data[name]
            models[name] = reference_model({k: baseline['info'][k] for k in eyes}, baseline['sdk'])
    return dict(models=models, candidate=candidate, opencv=cv2.__version__,
                scores={key: evaluate(model, views, square) for key, model in models.items()})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--mode', choices=MODES)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        if args.bag:
            result = extract(args.bag, args.mode)
            args.output.write_text(json.dumps(result, allow_nan=False))
        else:
            print(json.dumps(fit(json.load(sys.stdin)), allow_nan=False))
    except (ValueError, OSError, RuntimeError, cv2.error) as exc:
        print(f'カメラ校正エラー: {exc}', file=sys.stderr)
        return 1
    return 0
