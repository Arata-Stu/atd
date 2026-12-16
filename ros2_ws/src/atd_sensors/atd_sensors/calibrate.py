"""Notebook で D455 配信画像の校正候補を推定する。デバイスには書き込まない。"""
import argparse
from collections import deque
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

from .tui import Cancelled, RECORDING_PROFILES, choose

MODES = {'stereo_calib': ('infra1', 'infra2'), 'stereo_rgb_calib': ('infra1', 'infra2', 'color')}
PATTERN = (9, 6)
ROOT = Path('/data/record/rosbags')


def board(square_mm):
    points = np.zeros((math.prod(PATTERN), 3), np.float32)
    points[:, :2] = np.mgrid[:PATTERN[0], :PATTERN[1]].T.reshape(-1, 2) * (square_mm / 1000)
    return points


def gray(msg):
    fmt = msg.encoding.lower()
    channels = {'mono8': 1, '8uc1': 1, 'rgb8': 3, 'bgr8': 3}.get(fmt)
    if not channels or msg.step < msg.width * channels:
        raise ValueError(f'未対応の画像形式です {msg.encoding}, step={msg.step}')
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
    if channels == 1:
        return raw
    conversion = cv2.COLOR_RGB2GRAY if fmt == 'rgb8' else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(raw.reshape(msg.height, msg.width, 3), conversion)


def read_bag(path, eyes, info, sdk=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image

    topics = {}
    for eye in eyes:
        base = '/camera/camera/' + eye + '/'
        topics[base + ('image_raw' if eye == 'color' else 'image_rect_raw')] = eye, Image
        topics[base + 'camera_info'] = eye, CameraInfo
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    available = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for topic, (_, cls) in topics.items():
        if available.get(topic) != 'sensor_msgs/msg/' + cls.__name__:
            raise ValueError(f'校正用トピックがありません {topic}')
    reference = '/camera/calibration/reference'
    if sdk is not None and available.get(reference) == 'std_msgs/msg/String':
        from std_msgs.msg import String
        topics[reference] = None, String
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        eye, cls = topics[topic]
        msg = deserialize_message(raw, cls)
        if topic == reference:
            value = json.loads(msg.data)
            if sdk and sdk != value:
                raise ValueError('記録途中でカメラの基準値が変化しました')
            sdk.update(value)
            continue
        if cls is CameraInfo:
            value = dict(size=[msg.width, msg.height], frame=msg.header.frame_id,
                         model=msg.distortion_model, K=list(msg.k), D=list(msg.d), P=list(msg.p), R=list(msg.r))
            if info.setdefault(eye, value) != value:
                raise ValueError(f'{eye} の CameraInfo が記録途中で変更されています')
        else:
            yield eye, msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, msg


def samples(messages, eyes, rgb_ms):
    # header 時刻で近傍を探す。受信順の前後を許容し、各カメラの画像を一度だけ使用する。
    queues = {eye: deque(maxlen=64) for eye in eyes}
    previous = -1
    for eye, stamp, msg in messages:
        if stamp <= 0:
            raise ValueError('画像時刻が不正です')
        queues[eye].append((stamp, msg))
        if not all(queues.values()):
            continue
        limit = min(q[-1][0] for q in queues.values()) - 30_000_000
        while queues['infra1'] and queues['infra1'][0][0] <= limit:
            left = queues['infra1'].popleft()
            if left[0] - previous < 250_000_000 and previous >= 0:
                continue
            group = {'infra1': left}
            for key in eyes[1:]:
                q = queues[key]
                if not q:
                    break
                match = min(q, key=lambda pair: abs(pair[0] - left[0]))
                if abs(match[0] - left[0]) > (rgb_ms if key == 'color' else 1) * 1e6:
                    break
                group[key] = match
            else:
                for key in eyes[1:]:
                    q = queues[key]
                    while q and q[0][0] <= group[key][0]:
                        q.popleft()
                previous = left[0]
                yield group


def detect(group):
    corners = {}
    for eye, (_, msg) in group.items():
        found, pts = cv2.findChessboardCornersSB(gray(msg), PATTERN, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            return None
        # 同じ向きで取り付けられた D455 のカメラ間で盤面の 180 度反転を揃える。
        if corners:
            ref = corners['infra1']
            if np.vdot(pts[-1] - pts[0], ref[-1] - ref[0]) < 0:
                pts = pts[::-1].copy()
        corners[eye] = pts
    return corners


def collect(messages, eyes, rgb_ms, on_view=None):
    views, stamps, sizes = [], [], {}
    count = 0
    for group in samples(messages, eyes, rgb_ms):
        count += 1
        for key, (_, msg) in group.items():
            size = (msg.width, msg.height)
            if sizes.setdefault(key, size) != size:
                raise ValueError(f'{key} の解像度が途中で変わっています')
        corners = detect(group)
        if corners is None:
            continue
        # 静止中の同一姿勢が繰り返し推定を支配しないよう除く。
        if any(np.sqrt(np.mean((corners['infra1'] - v['infra1'])**2)) < sizes['infra1'][0] * .015
               for v in views):
            continue
        if on_view:
            on_view(group, corners)
        views.append(corners)
        stamps.append({eye: frame[0] for eye, frame in group.items()})
        print(f'校正板を採用 {len(views)} 組 / 同期候補 {count} 組', file=sys.stderr)
    if len(views) < (1 if on_view else 12):
        raise ValueError(f'異なる姿勢が{1 if on_view else 12}組以上必要です（同期候補 {count} 組、採用 {len(views)} 組）。画像・時刻・盤面を確認してください')
    return views, stamps, sizes, count


def solve(views, sizes, square_mm):
    if sizes['infra1'] != sizes['infra2']:
        raise ValueError('左右 IR の解像度が一致しません')
    objects = [board(square_mm)] * len(views)
    cameras, pairs, params = {}, {}, {}
    for eye, size in sizes.items():
        pts = [v[eye] for v in views]
        # IR は整列済み。追加の歪み補正を仮定せず、出力画像の有効焦点距離と主点を推定する。
        flags = 0 if eye == 'color' else (cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 |
                                          cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
        rms, k, dist, rotations, translations = cv2.calibrateCamera(objects, pts, size, None, None, flags=flags)
        if any(t[2, 0] <= 0 for t in translations) or not (0 < k[0, 2] < size[0] and 0 < k[1, 2] < size[1]):
            raise ValueError(f'{eye} の校正が不安定です。角度・位置の異なる画像を追加してください')
        normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rotations])
        if np.max(np.linalg.norm(normals - normals.mean(axis=0), axis=1)) < .12:
            raise ValueError('盤面の傾きが不足しています。上下・左右に傾けて撮影してください')
        params[eye] = pts, k, dist
        cameras[eye] = dict(size=size, K=k.tolist(), D=dist.ravel().tolist(), rms_px=rms)
    left, kl, dl = params['infra1']
    for eye in list(sizes):
        if eye == 'infra1':
            continue
        pts, k, dist = params[eye]
        rms, _, _, _, _, r, t, _, _ = cv2.stereoCalibrate(
            objects, left, pts, kl, dl, k, dist, sizes['infra1'], flags=cv2.CALIB_FIX_INTRINSIC)
        if eye == 'infra2' and t[0, 0] >= 0:
            raise ValueError('左右 IR の並び、盤面の対応を確認してください')
        pairs[eye + '_from_infra1'] = dict(R=r.tolist(), t_m=t.ravel().tolist(),
                                            baseline_m=float(np.linalg.norm(t)), rms_px=rms)
    dy = np.abs((np.array(left) - np.array(params['infra2'][0]))[..., 1])
    return dict(cameras=cameras, pairs=pairs, ir_vertical_error_px=dict(
        median=float(np.median(dy)), p95=float(np.percentile(dy, 95)), maximum=float(dy.max())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--mode', choices=MODES)
    parser.add_argument('--square-mm', type=float, help='印刷した9×6内点チェッカーボードの実測マス幅 [mm]')
    parser.add_argument('--rgb-ms', type=float, default=12, help='RGB と IR の許容時刻差 [ms]')
    args = parser.parse_args()
    mode = args.mode or choose('カメラ校正', [(k, RECORDING_PROFILES[k]) for k in MODES])
    path = args.bag
    if path is None:
        paths = sorted((p.parent for p in ROOT.rglob('metadata.yaml')), reverse=True)
        path = Path(choose('校正用 bag', [(str(p), str(p.relative_to(ROOT))) for p in paths]))
    square = args.square_mm if args.square_mm is not None else float(input('実測マス幅 [mm] > '))
    if not math.isfinite(square) or square <= 0 or not 0 <= args.rgb_ms <= 30:
        raise ValueError('マス幅は正の有限値、RGB 時刻差は 0〜30 ms を指定してください')
    eyes = MODES[mode]
    info = {}
    views, stamps, sizes, count = collect(read_bag(path, eyes, info), eyes, args.rgb_ms)
    if any(info.get(k, {}).get('size') != list(sizes[k]) for k in eyes):
        raise ValueError('CameraInfo が欠落しているか画像サイズが一致しません')
    result = solve(views, sizes, square)
    result.update(mode=mode, bag=str(path.resolve()), square_mm=square, inner_corners=PATTERN,
                  camera_info=info, sampled=count, accepted=len(views), stamps_ns=stamps,
                  rgb_tolerance_ms=args.rgb_ms if 'color' in eyes else None, opencv=cv2.__version__)
    payload = json.dumps(result, indent=2, allow_nan=False)
    now = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S_%f')
    output = Path('/data/results/runs/camera_calibration') / f'{now}_{mode}.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('x') as file:
        file.write(payload + '\n')
    print('校正候補を保存しました', output)
    print('左右 IR 縦ずれ [px]', result['ir_vertical_error_px'])
    for key, pair in result['pairs'].items():
        print(key, f"距離 {pair['baseline_m']*1000:.2f} mm / RMS {pair['rms_px']:.3f} px")


def entrypoint():
    try:
        main()
    except (Cancelled, EOFError, KeyboardInterrupt):
        return 130
    except (ValueError, OSError, RuntimeError, cv2.error) as error:
        print(f'カメラ校正エラー: {error}', file=sys.stderr)
        return 1
    return 0
