"""D455 bag に対して NDT バックエンドを個別に実行し、結果を比較する。"""
from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from contextlib import ExitStack
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from decimal import Decimal, InvalidOperation
import hashlib
import json
import math
import os
from pathlib import Path
from statistics import fmean
import subprocess
import sys
from uuid import uuid4

from .ndt_map_report import collect_cells, reconstruct_prior_xy, write_map_report
from .replay_viewer import start_rviz


BACKENDS = {
    'pcl': 'ndt_bag_replay',
    'cundt': 'ndt_bag_replay_cundt',
    'cuda': 'ndt_bag_replay_cuda',
}
COMPARISONS = {'both': ('pcl', 'cundt'), 'pcl-cuda': ('pcl', 'cuda')}
RUNS = Path('/data/results/runs/ndt_replay')
MAPS = Path('/data/results/maps')
TOPICS = {
    'depth_topic': '/camera/camera/depth/image_rect_raw',
    'camera_info_topic': '/camera/camera/depth/camera_info',
    'odom_topic': '/localization/rpm_imu/odom',
}
TIMINGS = ('deserialize_ms', 'dispatch_ms', 'projection_ms', 'upload_ms', 'solve_ms', 'download_ms',
           'quality_ms', 'publish_to_result_ms', 'replay_age_ms')
QUALITY = ('valid_pixels', 'points', 'inlier_fraction', 'inlier_rmse_m', 'correction_m',
           'correction_yaw_rad', 'geometry_ratio')
TRAJECTORY = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
FRAME_FIELDS = ('frame_index', 'stamp_ns', 'bag_receive_ns', 'status', 'common_gate', 'upload_bytes', *TRAJECTORY)
NUMBERS = {
    'rate': (1., '再生倍率'),
    'start_s': (0., 'bag 内の開始位置 [s]'),
    'duration_s': (0., '再生区間の長さ [s]。0 は bag の末尾まで'),
    'resolution': (.25, 'NDT のボクセル幅 [m]'),
    'leaf': (.05, '入力点群の間引き幅 [m]'),
    'min_depth': (.25, '照合対象とする最小奥行き [m]'),
    'max_depth': (4., '照合対象とする最大奥行き [m]'),
    'max_scan_points': (20000, '間引き後の入力点数上限'),
    'max_iterations': (30, 'NDT の反復回数上限'),
    'min_points': (100, '照合に必要な最小点数'),
    'inlier_distance': (.15, '共通品質判定の対応距離 [m]'),
    'min_inlier_fraction': (.35, '採用するために必要な地図との重なり率'),
    'max_translation_correction': (.75, '初期姿勢から許容する並進補正 [m]'),
    'max_yaw_correction': (.5, '初期姿勢から許容するヨー角補正 [rad]'),
    'max_odom_gap_s': (.15, 'オドメトリ補間に許容する観測間隔 [s]'),
    'min_geometry_ratio': (.005, '前後左右方向の拘束判定の下限。0 は無効'),
}


@dataclass(frozen=True)
class Frame:
    identity: tuple[int, int, int]
    status: str
    common_gate: str
    pose: tuple[float, float, float] | None
    timings: dict[str, float]
    quality: dict[str, float]
    upload_bytes: int
    download_bytes: int
    prior_xy: tuple[float, float] | None = None
    fused_pose: tuple[float, float, float] | None = None
    correction_stamp: int | None = None


def _finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('有限の数値を指定してください')
    return value


def _yaw(quaternion):
    norm = math.hypot(*quaternion)
    if not .99 <= norm <= 1.01:
        raise ValueError('姿勢の四元数が正規化されていません')
    x, y, z, w = (value / norm for value in quaternion)
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def read_samples(path):
    frames = {}
    frame_indices = set()
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        if not set(FRAME_FIELDS).issubset(reader.fieldnames or ()):
            raise ValueError(f'{path.name} に必要な列がありません')
        for row in reader:
            try:
                frame_index, stamp, received = (int(row[name]) for name in FRAME_FIELDS[:3])
                identity = frame_index, stamp, received
                status = row['status']
                if frame_index in frame_indices or frame_index < 0 or not status:
                    raise ValueError('重複したフレーム番号、または空の状態')
                timings = {name: _finite(row[name]) for name in TIMINGS if row.get(name)}
                quality = {name: _finite(row[name]) for name in QUALITY if row.get(name)}
                upload_bytes = int(row['upload_bytes'] or 0)
                download_bytes = int(row.get('download_bytes') or 0)
                if min(upload_bytes, download_bytes) < 0:
                    raise ValueError('転送バイト数が負です')
                pose = None
                if status == 'accepted':
                    x, y, _, *q = (_finite(row[name]) for name in TRAJECTORY)
                    pose = x, y, _yaw(q)
                prior_xy = None
                if row.get('prior_x') or row.get('prior_y'):
                    prior_xy = _finite(row['prior_x']), _finite(row['prior_y'])
                fused_columns = ('fused_x', 'fused_y', 'fused_yaw_rad')
                fused_pose = None
                if any(row.get(name) for name in fused_columns):
                    fused_pose = tuple(_finite(row[name]) for name in fused_columns)
                stamp_text = row.get('last_ndt_correction_stamp_ns')
                correction_stamp = int(stamp_text) if stamp_text else None
                if correction_stamp is not None and (fused_pose is None or not 0 < correction_stamp <= stamp):
                    raise ValueError('NDT 補正の時刻または補正済み姿勢が不正です')
            except (TypeError, ValueError) as error:
                raise ValueError(f'{path.name}:{reader.line_num}: {error}') from error
            frame_indices.add(frame_index)
            frames[identity] = Frame(identity, status, row['common_gate'] or 'not_evaluated', pose, timings, quality,
                                     upload_bytes, download_bytes, prior_xy, fused_pose, correction_stamp)
    return frames


def read_tum(path, *, planar=True):
    stamps, poses = [], []
    with path.open(encoding='utf-8') as stream:
        for number, line in enumerate(stream, 1):
            columns = line.split('#', 1)[0].split()
            if not columns:
                continue
            if len(columns) != 8:
                raise ValueError(f'{path.name}:{number}: TUM の列は stamp tx ty tz qx qy qz qw です')
            try:
                seconds = Decimal(columns[0])
                if not seconds.is_finite():
                    raise ValueError('タイムスタンプが非有限です')
                stamp = round(seconds * 1_000_000_000)
                if not 0 < stamp < 2**63 or (stamps and stamps[-1] >= stamp):
                    raise ValueError('タイムスタンプは正で昇順、重複なしが必要です')
                x, y, z, *q = (_finite(value) for value in columns[1:])
                yaw = _yaw(q)
                pose = (x, y, yaw) if planar else (x, y, z, *q)
            except (ValueError, InvalidOperation, OverflowError) as error:
                raise ValueError(f'{path.name}:{number}: {error}') from error
            stamps.append(stamp)
            poses.append(pose)
    if not poses:
        raise ValueError(f'{path.name} に軌跡がありません')
    return stamps, poses


def _wrapped(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _reference_pose(reference, stamp, max_gap):
    stamps, poses = reference
    index = bisect_left(stamps, stamp)
    if index < len(stamps) and stamps[index] == stamp:
        return poses[index]
    if index == 0 or index == len(stamps):
        return None
    lo, hi = stamps[index - 1], stamps[index]
    if hi - lo > max_gap:
        return None
    left, right = poses[index - 1], poses[index]
    weight = (stamp - lo) / (hi - lo)
    return (left[0] + weight * (right[0] - left[0]),
            left[1] + weight * (right[1] - left[1]),
            _wrapped(left[2] + weight * _wrapped(right[2] - left[2])))


def _stats(samples):
    values = sorted(samples)
    if not values:
        return None

    def percentile(fraction):
        index = (len(values) - 1) * fraction
        lower, upper = math.floor(index), math.ceil(index)
        return values[lower] + (index - lower) * (values[upper] - values[lower])

    return {'count': len(values), 'mean': fmean(values), 'p50': percentile(.5),
            'p95': percentile(.95), 'p99': percentile(.99), 'max': values[-1]}


def _difference(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), math.degrees(abs(_wrapped(a[2] - b[2])))


def _errors(errors):
    count = len(errors)
    if not count:
        return {'pairs': 0, 'xy_m': None, 'yaw_deg': None}

    def error_stats(values):
        return {**_stats(values), 'rmse': math.hypot(*values) / math.sqrt(count)}

    xy, yaw = zip(*errors)
    return {'pairs': count, 'xy_m': error_stats(xy), 'yaw_deg': error_stats(yaw)}


def _reference_errors(frames, reference, max_gap):
    errors = []
    for frame in frames:
        if frame.pose is not None:
            reference_pose = _reference_pose(reference, frame.identity[1], max_gap)
            if reference_pose is not None:
                errors.append(_difference(frame.pose, reference_pose))
    return _errors(errors)


def read_vslam_intervals(path, intervals):
    rows = []
    with path.open(encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream):
            point = (_finite(row['x_m']), _finite(row['y_m']),
                     _yaw(tuple(_finite(row[key]) for key in ('qx', 'qy', 'qz', 'qw'))))
            rows.append((int(row['stamp_ns']), int(row['epoch']), point))
    starts, tracks = [], []
    offset = 0
    for interval in intervals:
        count = interval['samples']
        samples = rows[offset:offset + count]
        if count < 1 or len(samples) != count:
            raise ValueError('VSLAM の追跡区間と軌跡の件数が一致しません')
        stamps, epochs, poses = zip(*samples)
        if (stamps[0] != interval['first_stamp_ns'] or stamps[-1] != interval['last_stamp_ns'] or
            any(epoch != interval['epoch'] for epoch in epochs) or
            any(a >= b for a, b in zip(stamps, stamps[1:])) or
            (tracks and stamps[0] < tracks[-1][0][-1])):
            raise ValueError('VSLAM の追跡区間と軌跡の時刻・追跡世代が一致しません')
        starts.append(stamps[0])
        tracks.append((stamps, poses))
        offset += count
    if not tracks or offset != len(rows):
        raise ValueError('VSLAM の有効な追跡区間と軌跡が必要です')
    return starts, tracks


def load_vslam_run(path, pcd, bag_digest):
    from .assets import map_metadata

    path = path.resolve()
    report_path = path / 'report.json'
    report = json.loads(report_path.read_text(encoding='utf-8'))
    if (report.get('schema') != 'atd.localization.validation.v1' or report.get('backend') != 'cuvslam' or
        report.get('map_correction_source') != 'cuvslam' or report.get('frame') != 'map' or
        report.get('body_frame') != 'base_link' or report.get('trajectory') != 'trajectory.csv'):
        raise ValueError('cuVSLAM の保存地図検証結果を --vslam-run に指定してください')
    if report.get('metadata_sha256') != bag_digest:
        raise ValueError('cuVSLAM と NDT replay の bag metadata SHA-256 が一致しません')
    if pcd.parent.name == 'dense_pointcloud':
        map_folder = pcd.parent.parent
    elif pcd.parent.parent.name in ('dense_pointcloud_ranges', 'dense_pointcloud_realsense'):
        map_folder = pcd.parents[2]
    else:
        raise ValueError('生成済みの NDT 用点群地図を指定してください')
    if map_folder.name != report.get('map_id'):
        raise ValueError('cuVSLAM と同じ保存地図から生成された PCD が必要です')
    metadata = map_metadata(map_folder.parent.parent, map_folder.name)
    pcd_info = json.loads((pcd.parent / 'metadata.json').read_text(encoding='utf-8'))
    if metadata['map_sha256'] != report.get('map_sha256') or pcd_info.get('frame') != 'map':
        raise ValueError('cuVSLAM の地図ハッシュまたは PCD の座標系が一致しません')
    trajectory = path / 'trajectory.csv'
    provenance = dict(path=str(path), map_id=map_folder.name, vslam_map_sha256=metadata['map_sha256'],
                      report_sha256=_digest(report_path), trajectory_sha256=_digest(trajectory))
    return provenance, read_vslam_intervals(trajectory, report['tracking_intervals'])


def compare_vslam(directory, frames, vslam, reference, max_gap_ns):
    starts, tracks = vslam
    counts = Counter()
    differences = []
    since_correction = {'ndt_update': [], 'ekf_propagated': [], 'before_first_ndt': []}
    reference_errors = {'cuvslam': [], 'ekf_ndt': []}
    table = directory / 'vslam_vs_ekf_ndt.csv'
    with table.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('stamp_ns', 'ndt_status', 'cuvslam_x_m', 'cuvslam_y_m', 'cuvslam_yaw_rad',
                         'ekf_ndt_x_m', 'ekf_ndt_y_m', 'ekf_ndt_yaw_rad', 'last_ndt_correction_stamp_ns',
                         'xy_difference_m', 'yaw_difference_deg'))
        for frame in sorted(frames.values(), key=lambda f: f.identity):
            stamp = frame.identity[1]
            if stamp <= 0 or frame.status == 'invalid_depth_stamp':
                continue
            counts['depth'] += 1
            index = bisect_right(starts, stamp) - 1
            visual = _reference_pose(tracks[index], stamp, max_gap_ns) if index >= 0 else None
            fused = frame.fused_pose
            counts['cuvslam_available'] += visual is not None
            counts['ekf_ndt_available'] += fused is not None
            error = ('', '')
            if visual is not None and fused is not None:
                error = _difference(visual, fused)
                differences.append(error)
                if frame.correction_stamp is None:
                    phase = 'before_first_ndt'
                else:
                    phase = 'ndt_update' if frame.correction_stamp == stamp else 'ekf_propagated'
                since_correction[phase].append(error)
                truth = _reference_pose(reference, stamp, max_gap_ns) if reference is not None else None
                if truth is not None:
                    reference_errors['cuvslam'].append(_difference(visual, truth))
                    reference_errors['ekf_ndt'].append(_difference(fused, truth))
            writer.writerow((stamp, frame.status, *(visual or ('', '', '')), *(fused or ('', '', '')),
                             frame.correction_stamp, *error))
    return dict(csv=table.name, depth_frames=counts['depth'],
                cuvslam_available_frames=counts['cuvslam_available'], ekf_ndt_available_frames=counts['ekf_ndt_available'],
                difference=_errors(differences), difference_by_correction={k: _errors(v) for k, v in since_correction.items()},
                independent_reference_on_common_frames={k: _errors(v) for k, v in reference_errors.items()}
                if reference is not None else None)


def summarize(frames, manifest, reference=None, max_reference_gap_ns=200_000_000):
    elapsed = _finite(manifest['wall_elapsed_s'])
    published, received = (int(manifest[key]) for key in ('published_frames', 'received_frames'))
    if elapsed <= 0 or not 0 < len(frames) <= received <= published:
        raise ValueError('manifest の再生経過時間またはフレーム数が不正です')
    rows = list(frames.values())
    accepted = sum(frame.pose is not None for frame in rows)
    attempted = sum('solve_ms' in frame.timings for frame in rows)
    stamps = sorted({frame.identity[1] for frame in rows if frame.identity[1] > 0})
    bag_hz = (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0]) if len(stamps) > 1 else None
    accepted_stamps = sorted({frame.identity[1] for frame in rows
                              if frame.pose is not None and frame.identity[1] > 0})
    gap_boundaries = stamps[:1] + accepted_stamps + stamps[-1:]
    return {
        'manifest': manifest,
        'counts': {'published': published, 'received': received, 'attempted': attempted,
                   'accepted': accepted, 'rejected': len(rows) - accepted,
                   'missing_at_subscriber': published - received, 'without_result_row': received - len(rows)},
        'status_counts': dict(sorted(Counter(frame.status for frame in rows).items())),
        'common_gate_counts': dict(sorted(Counter(frame.common_gate for frame in rows).items())),
        'accepted_fraction': accepted / published,
        'max_correction_gap_s': max((b - a for a, b in zip(gap_boundaries, gap_boundaries[1:])), default=0) / 1e9,
        'hz': {'depth_stamp': bag_hz, 'published_wall': published / elapsed, 'received_wall': received / elapsed,
               'attempted_wall': attempted / elapsed, 'accepted_wall': accepted / elapsed},
        'latency_ms': {name: _stats(frame.timings[name] for frame in rows if name in frame.timings)
                       for name in TIMINGS},
        'quality': {name: _stats(frame.quality[name] for frame in rows if name in frame.quality)
                    for name in QUALITY},
        'accepted_publish_to_result_ms': _stats(frame.timings['publish_to_result_ms'] for frame in rows
                                                if frame.pose is not None and 'publish_to_result_ms' in frame.timings),
        'scan_upload_bytes': sum(frame.upload_bytes for frame in rows),
        'download_bytes': sum(frame.download_bytes for frame in rows),
        'reference': _reference_errors(rows, reference, max_reference_gap_ns) if reference is not None else None,
    }


def compare(pcl, gpu, reference=None, max_reference_gap_ns=200_000_000, *, gpu_backend='cundt'):
    common = sorted(pcl.keys() & gpu.keys())
    paired = [key for key in common if pcl[key].pose is not None and gpu[key].pose is not None]
    pcl_only_accepted = sum(pcl[key].pose is not None and gpu[key].pose is None for key in common)
    gpu_only_accepted = sum(pcl[key].pose is None and gpu[key].pose is not None for key in common)
    shared_gate_decisions = Counter((pcl[key].common_gate == 'accepted', gpu[key].common_gate == 'accepted')
                                    for key in common)
    latencies = {}
    for metric in TIMINGS:
        pairs = [(pcl[key].timings[metric], gpu[key].timings[metric]) for key in common
                 if metric in pcl[key].timings and metric in gpu[key].timings]
        latencies[metric] = {
            'pcl': _stats(cpu for cpu, _ in pairs),
            gpu_backend: _stats(device for _, device in pairs),
            f'{gpu_backend}_minus_pcl': _stats(device - cpu for cpu, device in pairs),
        }
    result = {
        'input_frames_match': bool(common) and pcl.keys() == gpu.keys(),
        'common_frames': len(common),
        'pcl_only_frames': len(pcl) - len(common),
        f'{gpu_backend}_only_frames': len(gpu) - len(common),
        'both_accepted': len(paired),
        'pcl_only_accepted_on_common_frames': pcl_only_accepted,
        f'{gpu_backend}_only_accepted_on_common_frames': gpu_only_accepted,
        'both_rejected_on_common_frames': len(common) - len(paired) - pcl_only_accepted - gpu_only_accepted,
        'common_gate_pass_on_common_frames': {
            'both': shared_gate_decisions[True, True], 'pcl_only': shared_gate_decisions[True, False],
            f'{gpu_backend}_only': shared_gate_decisions[False, True], 'neither': shared_gate_decisions[False, False],
        },
        'latency_ms_on_common_frames': latencies,
        'pose_difference': _errors([_difference(pcl[key].pose, gpu[key].pose) for key in paired]),
    }
    if reference is not None:
        result['reference_on_both_accepted'] = {
            name: _reference_errors((frames[key] for key in paired), reference, max_reference_gap_ns)
            for name, frames in (('pcl', pcl), (gpu_backend, gpu))
        }
    return result


def _parser():
    parser = argparse.ArgumentParser(
        prog='atd replay ndt', description='保存済み PCD に D455 Depth の点群を照合し NDT の結果を比較します。')
    parser.add_argument('bag', nargs='?', type=Path, metavar='BAG', help='コンテナ内の rosbag ディレクトリ')
    parser.add_argument('pcd', nargs='?', type=Path, metavar='PCD', help='コンテナ内の map 座標の XYZ PCD')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--map-report', type=Path, metavar='RUN',
                      help='保存済み replay の採否マップと格子ごとの集計を生成')
    mode.add_argument('--pcd-report', type=Path, metavar='PCD',
                      help='ATD の PCD の点間隔と NDT セル内の点数を集計（bag 不要）')
    mode.add_argument('--experiment', action='store_true', help='対話で NDT の比較条件を指定')
    mode.add_argument('--sweep-max-depth', type=float, nargs='+', metavar='M',
                      help='同じ PCD で照合上限を順に比較')
    mode.add_argument('--sweep-resolution', type=float, nargs='+', metavar='M',
                      help='同じ PCD で NDT のセル幅を順に比較')
    mode.add_argument('--sweep-maps', type=Path, nargs='+', metavar='PCD',
                      help='同じ照合条件で基準 PCD と追加の PCD を比較')
    parser.add_argument('--from-run', type=Path, metavar='RUN',
                        help='既存の replay 結果から bag・PCD・初期姿勢・設定を再利用')
    parser.add_argument('--vslam-run', type=Path, metavar='RUN',
                        help='記録済み RPM＋IMU EKF を NDT で補正し、同じ bag の cuVSLAM 検証結果と比較')
    parser.add_argument('--map-cell-size', type=float, default=.5, metavar='METERS',
                        help='採否マップの格子幅 [m]（既定 0.5）')
    parser.add_argument('--initial-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='最初の有効 Depth に対応する map → base_link の x [m]、y [m]、yaw [rad]')
    parser.add_argument('--initial-z', type=float, default=0., help='初期姿勢の z [m]（既定 0）')
    parser.add_argument('--backend', choices=(*BACKENDS, *COMPARISONS),
                        help='cuda は ATD の CUDA NDT。pcl-cuda は PCL と ATD CUDA NDT の比較。'
                             'both（既定）は PCL と NVIDIA cuNDT の比較')
    parser.add_argument('--visualization', choices=('on', 'off'), default='on',
                        help='PCD 地図と照合前後の Depth 点群を表示する（既定 on）')
    parser.add_argument('--output', type=Path, help=f'新規結果ディレクトリ（既定 {RUNS}/<run>）')
    parser.add_argument('--cundt-library', type=Path,
                        help='ビルド時と同じ cuNDT 共有ライブラリであることを確認するパス。'
                             'ATD_CUNDT_LIBRARY でも指定可')
    parser.add_argument('--reference-tum', type=Path,
                        help='Depth と同じ ROS 時刻・map → base_link の独立参照軌跡')
    prior = parser.add_mutually_exclusive_group()
    prior.add_argument('--odom-tum', type=Path,
                       help='bag 内のオドメトリに代えて使う、同じ bag から作った連続 odom → base_link 軌跡')
    prior.add_argument('--odom-topic', default=TOPICS['odom_topic'], help=f'既定 {TOPICS["odom_topic"]}')
    parser.add_argument('--reference-max-gap', type=float, default=.2, metavar='SECONDS',
                        help='参照軌跡の補間に許容する最大間隔 [s]（既定 0.2）')
    parser.add_argument('--domain', type=int, default=96, help='ROS domain（既定 96、ローカル探索のみ）')
    for key, default in TOPICS.items():
        if key != 'odom_topic':
            parser.add_argument('--' + key.replace('_', '-'), default=default, help=f'既定 {default}')
    for key, (default, help_text) in NUMBERS.items():
        flag = key.removesuffix('_s') if key in ('start_s', 'duration_s') else key
        parser.add_argument('--' + flag.replace('_', '-'), dest=key, type=type(default),
                            default=None if key == 'max_depth' else default,
                            help=f'{help_text}（既定 {default:g}）')
    return parser


def _pcd_metadata(path):
    try:
        info = json.loads((path.parent / 'metadata.json').read_text(encoding='utf-8'))
        if isinstance(info, dict):
            return info
    except (OSError, ValueError):
        pass
    return {}


def _pcd_integration_distance(path):
    value = _pcd_metadata(path).get('integration_distance_m')
    return float(value) if type(value) in (float, int) and 0 < value < math.inf else None


def _pcd_choices(root):
    choices = {}
    for pattern in ('*/dense_pointcloud/*.pcd', '*/dense_pointcloud_ranges/*/*.pcd',
                    '*/dense_pointcloud_realsense/*/*.pcd'):
        for path in root.glob(pattern):
            if path.is_file():
                value = _pcd_integration_distance(path)
                distance = str(value).removesuffix('.0') + ' m' if value is not None else '記録なし'
                source = _pcd_metadata(path).get('depth_source')
                label = {'foundationstereo': 'FoundationStereo', 'realsense': 'RealSense D455'}.get(source)
                source_label = f' · {label}' if label else ''
                choices[f'{path.relative_to(root)}{source_label} · Nvblox 統合距離 {distance}'] = path
    return choices


def _choose_max_depth(choose, min_depth, map_distance):
    default = NUMBERS['max_depth'][0]
    distances = {2., 3., 5., 6., 8.}
    if map_distance is not None:
        distances.add(map_distance)
    options = {f'{default:g} m（既定）': default} if default > min_depth else {}
    for distance in sorted(distances - {default}):
        if distance > min_depth:
            options[str(distance).removesuffix('.0') + ' m'] = distance
    custom = '距離を入力'
    selection = choose('D455 の照合に使う最大奥行き', [*options, custom], preserve_order=True)
    if selection == custom:
        return _finite(input('D455 の最大奥行き [m]: ').strip())
    return options[selection]


def _inputs(args):
    if args.bag is None or args.pcd is None or args.initial_pose is None:
        if not sys.stdin.isatty():
            raise ValueError('非対話端末では BAG、PCD、--initial-pose X Y YAW を指定してください')
        from .replay import choose

        if args.bag is None:
            args.bag = Path(choose('rosbag', [str(p.parent) for p in Path('/data/record/rosbags').rglob('metadata.yaml')]))
        if args.pcd is None:
            choices = _pcd_choices(MAPS)
            args.pcd = choices[choose('PCD 地図', choices)]
        if args.backend is None:
            backend = choose('NDT', [
                'both · PCL と NVIDIA cuNDT を比較', 'pcl-cuda · PCL と ATD CUDA NDT を比較',
                'pcl · PCL のみ', 'cuda · ATD CUDA NDT のみ', 'cundt · NVIDIA cuNDT のみ',
            ])
            args.backend = backend.split()[0]
        if args.max_depth is None:
            args.max_depth = _choose_max_depth(choose, args.min_depth, _pcd_integration_distance(args.pcd))
        if args.initial_pose is None:
            fields = input('開始地点の map 座標 X [m] Y [m] YAW [rad]（空白区切り）: ').split()
            if len(fields) != 3:
                raise ValueError('初期姿勢の x、y、ヨー角が必要です')
            args.initial_pose = [_finite(value) for value in fields]
    if args.max_depth is None:
        args.max_depth = NUMBERS['max_depth'][0]
    args.backend = args.backend or ('pcl' if args.vslam_run is not None else 'both')
    args.bag, args.pcd = args.bag.resolve(), args.pcd.resolve()
    if not (args.bag / 'metadata.yaml').is_file():
        raise ValueError(f'rosbag の metadata.yaml がありません: {args.bag}')
    if args.pcd.suffix.lower() != '.pcd' or not args.pcd.is_file():
        raise ValueError(f'照合用 PCD がありません: {args.pcd}')
    if not 0 <= args.domain <= 232:
        raise ValueError('--domain は 0〜232 の整数で指定してください')
    initial = [*args.initial_pose, args.initial_z]
    if not all(math.isfinite(value) for value in initial):
        raise ValueError('初期姿勢には有限の数値を指定してください')
    for key in NUMBERS:
        value = getattr(args, key)
        if not math.isfinite(value) or value < 0 or (
            value == 0 and key not in ('start_s', 'duration_s', 'min_geometry_ratio')
        ):
            raise ValueError(f'{key} が範囲外です')
    if (args.min_depth >= args.max_depth or args.min_points > args.max_scan_points or
        not 0 < args.min_inlier_fraction <= 1 or not 0 <= args.min_geometry_ratio <= 1):
        raise ValueError('Depth の範囲、入力点数、重なり率、または拘束判定の設定が矛盾しています')
    if not math.isfinite(args.reference_max_gap) or args.reference_max_gap <= 0:
        raise ValueError('--reference-max-gap は正の有限値で指定してください')
    for key in TOPICS:
        if not getattr(args, key).startswith('/'):
            raise ValueError(f'{key} には絶対トピック名を指定してください')
    if args.cundt_library is None and (library := os.environ.get('ATD_CUNDT_LIBRARY')):
        args.cundt_library = Path(library)
    if args.cundt_library is not None:
        args.cundt_library = args.cundt_library.resolve()


def _common_parameters(args):
    x, y, yaw = args.initial_pose
    return {'bag_path': str(args.bag), 'map_path': str(args.pcd), 'initial_x': x, 'initial_y': y,
            'initial_z': args.initial_z, 'initial_yaw': yaw, 'visualization': args.visualization == 'on',
            **{key: getattr(args, key) for key in (*TOPICS, *NUMBERS)}}


def _command(name, output, settings, library):
    parameters = {**settings, 'output_dir': str(output), 'backend': name}
    if name == 'cundt' and library is not None:
        parameters['cundt_library'] = str(library)
    command = ['ros2', 'run', 'atd_localization', BACKENDS[name], '--ros-args']
    for key, value in parameters.items():
        command.extend(('-p', f'{key}:={json.dumps(value, ensure_ascii=False)}'))
    return command


def _digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def map_report(directory, cell_size):
    if not math.isfinite(cell_size) or cell_size < .001:
        raise ValueError('--map-cell-size に 0.001 m 以上の有限値を指定してください')
    directory = directory.resolve()
    report = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    if report.get('schema') != 'atd-ndt-replay-v1':
        raise ValueError('NDT replay の結果ディレクトリを指定してください')
    settings = report['settings']
    panels = {}
    prior = None
    for name, backend in report['backends'].items():
        if name not in BACKENDS or backend.get('outcome') != 'completed':
            continue
        frames = read_samples(directory / name / 'samples.csv')
        recover = None
        attempts_without_xy = any(f.prior_xy is None and 'solve_ms' in f.timings for f in frames.values())
        anchor = backend['manifest'].get('initial_anchor_stamp_ns')
        if attempts_without_xy and anchor and report.get('odom_prior_sha256'):
            if prior is None:
                path = directory / 'odom_prior.json'
                payload = path.read_bytes()
                if hashlib.sha256(payload).hexdigest() != report['odom_prior_sha256']:
                    raise ValueError('保存済みオドメトリと summary の SHA-256 が一致しません')
                rows = json.loads(payload)
                prior = [row[0] for row in rows], [row[1:] for row in rows]
            recover = reconstruct_prior_xy(*prior, anchor, settings)
        panels[name] = collect_cells(frames, cell_size, recover)
    if not any(cells for cells, _ in panels.values()):
        raise ValueError('照合前の位置がありません。更新後に再生するか、--odom-tum を使った結果を指定してください')
    pcd = Path(settings['map_path'])
    if _digest(pcd) != report['map_sha256']:
        raise ValueError('PCD と summary の SHA-256 が一致しません')
    projection = subprocess.run(['ros2', 'run', 'atd_localization', 'ndt_map_xy', str(pcd)],
                                stdout=subprocess.PIPE, text=True)
    if projection.returncode:
        raise ValueError('地図の XY 投影に失敗しました。atd_localization のビルドを確認してください')
    points = [tuple(_finite(value) for value in row.split(',')) for row in projection.stdout.splitlines()]
    if any(len(point) != 2 for point in points):
        raise ValueError('地図の XY 投影の列数が不正です')
    for path in write_map_report(directory, points, panels, cell_size):
        print(f'採否マップ {path}')
    return 0


def _start_visualization(args, output, environment, children):
    if args.visualization == 'off':
        return None, {'enabled': False, 'rviz': 'disabled'}

    log = output / 'rviz.log'
    with log.open('x', encoding='utf-8') as stream:
        try:
            from atd_mapping.capture_snapshot import stop

            rviz = start_rviz(args.domain, config_name='ndt_replay.rviz', use_sim_time=False,
                              environment=environment, log=stream)
        except (ImportError, LookupError, OSError, ValueError) as error:
            print(str(error), file=stream)
            print(f'RViz を起動できません。点群を ROS domain {args.domain} に配信して再生します。{error}',
                  file=sys.stderr, flush=True)
            return None, {'enabled': True, 'rviz': 'unavailable', 'log': log.name, 'error': str(error)}

    children.callback(stop, rviz)
    return rviz, {'enabled': True, 'rviz': 'started', 'log': log.name}


def _log_tail(path):
    try:
        with path.open('rb') as stream:
            end = stream.seek(0, os.SEEK_END)
            offset = max(0, end - 4096)
            stream.seek(offset)
            tail = stream.read(4096)
    except OSError:
        return []
    if offset and b'\n' in tail.rstrip(b'\n'):
        tail = tail.split(b'\n', 1)[1]
    lines = tail.decode('utf-8', errors='replace').splitlines()
    return [line for line in lines if line.strip()][-6:]


def _run_backend(name, output, settings, library, environment, reference, max_gap):
    directory = output / name
    directory.mkdir()
    log = output / (name + '.log')
    command = _command(name, directory, settings, library)
    report = {'outcome': 'failed', 'log': log.name, 'command': command}
    print(f'[{name}] 再生開始 · ログ {log}', flush=True)
    try:
        with log.open('x', encoding='utf-8') as stream:
            try:
                result = subprocess.run(command, env=environment, stdout=stream, stderr=subprocess.STDOUT)
            except OSError as error:
                stream.write(f'{error}\n')
                raise
        report['exit_code'] = result.returncode
        if result.returncode:
            raise ValueError(f'再生プロセスが終了コード {result.returncode} を返しました')
        manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
        if not isinstance(manifest, dict) or manifest.get('backend') != name:
            raise ValueError('manifest のバックエンドが実行条件と一致しません')
        if (settings.get('ekf_ndt_feedback') and
            manifest.get('prior_mode') != 'accepted_ndt_updates_map_from_ekf_odom'):
            raise ValueError('EKF＋NDT の補正が有効になっていません。atd_localization を再ビルドしてください')
        frames = read_samples(directory / 'samples.csv')
        report.update(summarize(frames, manifest, reference, max_gap), outcome='completed')
        print(f'[{name}] 採用 {report["counts"]["accepted"]} / {report["counts"]["published"]} '
              f'· 実効 {report["hz"]["accepted_wall"]:.2f} Hz', flush=True)
        return report, frames
    except (OSError, TypeError, ValueError, KeyError) as error:
        tail = _log_tail(log)
        if 'No executable found' in tail:
            build = 'atd ros2-build --full --packages-up-to atd_localization'
            if name == 'cuda':
                build += ' --cmake-args -DATD_ENABLE_CUDA_NDT=ON'
            elif name == 'cundt':
                build += ' --cmake-args -DATD_CUNDT_LIBRARY=/path/to/libcudandt.so -DATD_CUNDT_INCLUDE_DIR=/path/to/include'
            error = f'atd_localization の {BACKENDS[name]} が見つかりません。ビルド例: {build}'
        report['error'] = str(error)
        if tail:
            report['log_tail'] = tail
        details = '\n'.join(f'[{name}] {line}' for line in tail)
        message = f'[{name}] {error} · {log}'
        print(f'{message}\n{details}' if details else message, file=sys.stderr, flush=True)
        return report, None


def run(args):
    _inputs(args)
    status, _, _ = _run_validated(args)
    return status


def _run_validated(args):
    if args.vslam_run is not None and args.odom_tum is not None:
        raise ValueError('--vslam-run は bag に記録された EKF odom を使います。--odom-tum は指定できません')
    reference = read_tum(args.reference_tum) if args.reference_tum else None
    odometry = None
    if args.odom_tum is not None:
        args.odom_tum = args.odom_tum.resolve()
        odometry = read_tum(args.odom_tum, planar=False)
        if len(odometry[0]) < 2:
            raise ValueError('--odom-tum には連続した2件以上の姿勢が必要です')
        if args.reference_tum and args.reference_tum.samefile(args.odom_tum):
            raise ValueError('--odom-tum と --reference-tum には独立した軌跡を指定してください')
    max_gap = round(Decimal(str(args.reference_max_gap)) * 1_000_000_000)
    timestamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    output = (args.output or (RUNS / f'{timestamp}_{uuid4().hex[:8]}')).resolve()
    settings = _common_parameters(args)
    settings_hashes = {'map_sha256': _digest(args.pcd), 'bag_metadata_sha256': _digest(args.bag / 'metadata.yaml')}
    vslam = None
    if args.vslam_run is not None:
        vslam_source, vslam = load_vslam_run(args.vslam_run, args.pcd, settings_hashes['bag_metadata_sha256'])
        settings_hashes['vslam_source'] = vslam_source
        settings['ekf_ndt_feedback'] = True
    output.mkdir(parents=True, exist_ok=False)
    if odometry is not None:
        # Both solvers consume the same validated 3D poses with integer ROS timestamps.
        prior_path = output / 'odom_prior.json'
        rows = ([stamp, *pose] for stamp, pose in zip(*odometry))
        with prior_path.open('x', encoding='utf-8') as stream:
            stream.write('[\n' + ',\n'.join(json.dumps(row, allow_nan=False) for row in rows) + '\n]\n')
        settings['odom_poses_path'] = str(prior_path)
        settings_hashes['odom_tum'] = str(args.odom_tum)
        settings_hashes['odom_prior_sha256'] = _digest(prior_path)
    environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_STATIC_PEERS='')
    selected = COMPARISONS.get(args.backend, (args.backend,))
    frames, backends = {}, {}
    with ExitStack() as children:
        rviz, visualization = _start_visualization(args, output, environment, children)
        for name in selected:
            wait_for_subscribers = rviz is not None and rviz.poll() is None
            backend_settings = dict(settings, visualization_wait_for_subscribers=wait_for_subscribers)
            report, results = _run_backend(
                name, output, backend_settings, args.cundt_library, environment, reference, max_gap)
            backends[name] = report
            if results is not None:
                frames[name] = results
                if vslam is not None:
                    evaluation = compare_vslam(output / name, results, vslam, reference, max_gap)
                    report['vslam_evaluation'] = evaluation
                    distance = evaluation['difference']
                    if distance['pairs']:
                        print(f'[{name}] cuVSLAM と {distance["pairs"]} 件対応 · '
                              f'XY 差 p95 {distance["xy_m"]["p95"]:.3f} m', flush=True)
        comparison = None
        if len(frames) == 2:
            cpu, gpu = selected
            comparison = compare(frames[cpu], frames[gpu], reference, max_gap, gpu_backend=gpu)
        without_attempts = [name for name in frames if not backends[name]['counts']['attempted']]
        complete = len(frames) == len(backends) and not without_attempts and (
            comparison is None or comparison['input_frames_match'])
        if vslam is not None:
            for name in frames:
                if not backends[name]['vslam_evaluation']['difference']['pairs']:
                    complete = False
                    print(f'[{name}] cuVSLAM と EKF＋NDT の時刻が対応しませんでした。', file=sys.stderr)
        if rviz is not None and (rviz_exit := rviz.poll()) is not None:
            visualization['rviz_exit_code'] = rviz_exit
            if rviz_exit:
                print(f'RViz が終了コード {rviz_exit} で終了しました。{output / "rviz.log"} を確認してください。',
                      file=sys.stderr, flush=True)
        result = {'schema': 'atd-ndt-replay-v1', 'outcome': 'completed' if complete else 'incomplete',
                  'settings': settings, **settings_hashes, 'domain': args.domain, 'visualization': visualization,
                  'reference_tum': str(args.reference_tum.resolve()) if args.reference_tum else None,
                  'reference_max_gap_s': args.reference_max_gap if reference is not None else None,
                  'backends': backends, 'comparison': comparison}
        summary = output / 'summary.json'
        with summary.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write('\n')
        print(f'比較結果 {summary}', flush=True)
        if without_attempts:
            print(f'照合まで進んだフレームがありません（{", ".join(without_attempts)}）。採否の内訳を確認してください。',
                  file=sys.stderr)
        if comparison is not None and not comparison['input_frames_match']:
            print('比較対象の Depth フレームが一致しません。共通フレーム数を確認してください。', file=sys.stderr)
        if rviz is not None and rviz.poll() is None and frames and sys.stdin.isatty():
            print('点群の重なりを確認後、RViz を閉じてください。', flush=True)
            try:
                rviz.wait()
            except KeyboardInterrupt:
                pass  # 結果保存後の Ctrl+C は表示のみ終了する。
    return (0 if complete else 1), result, frames


def _replay_defaults(path):
    report = json.loads((path / 'summary.json').read_text(encoding='utf-8'))
    if report.get('schema') != 'atd-ndt-replay-v1':
        raise ValueError('--from-run に NDT replay の結果ディレクトリを指定してください')
    saved = report['settings']
    backends = tuple(report['backends'])
    backend = backends[0] if len(backends) == 1 else next(
        (name for name, pair in COMPARISONS.items() if set(pair) == set(backends)), None)
    defaults = {key: saved[key] for key in (*TOPICS, *NUMBERS, 'initial_z') if key in saved}
    defaults.update(bag=Path(saved['bag_path']), pcd=Path(saved['map_path']), backend=backend,
                    initial_pose=[saved[f'initial_{axis}'] for axis in ('x', 'y', 'yaw')])
    for key in ('odom_tum', 'reference_tum'):
        if report.get(key):
            defaults[key] = Path(report[key])
    if report.get('vslam_source'):
        defaults['vslam_run'] = Path(report['vslam_source']['path'])
    if report.get('reference_max_gap_s') is not None:
        defaults['reference_max_gap'] = report['reference_max_gap_s']
    if 'domain' in report:
        defaults['domain'] = report['domain']
    return defaults


def _choose_experiment_axis(args):
    if not sys.stdin.isatty():
        raise ValueError('--experiment は対話端末で実行してください')
    from .replay import choose

    axes = {'D455 の最大奥行き': ('sweep_max_depth', '4 5 6'),
            'NDT のボクセル幅': ('sweep_resolution', '0.25 0.35 0.50')}
    map_axis = '地図（生成済み PCD）'
    axis = choose('比較する設定', [*axes, map_axis], preserve_order=True)
    if axis == map_axis:
        return True
    key, defaults = axes[axis]
    values = input(f'{axis} [m]（空白区切り、Enter で {defaults}）: ').split()
    setattr(args, key, [_finite(value) for value in values or defaults.split()])
    return False


def _experiment_cases(args):
    if args.sweep_maps is not None:
        maps = [args.pcd, *(path.resolve() for path in args.sweep_maps)]
        sources = set()
        for path in maps:
            if path.suffix.lower() != '.pcd' or not path.is_file():
                raise ValueError(f'照合用 PCD がありません: {path}')
            info = _pcd_metadata(path)
            if info.get('frame', 'map') != 'map':
                raise ValueError(f'PCD は map 座標である必要があります: {path}')
            sources.add(info.get('frames_meta_sha256') or '')
        if len(sources) != 1 or '' in sources:
            print('PCD の生成元が一致することを確認できません。地図原点・向きと生成元を確認してください。',
                  file=sys.stderr)
        return 'pcd', maps
    if args.sweep_resolution is not None:
        return 'resolution', args.sweep_resolution
    return 'max_depth', args.sweep_max_depth


def experiment(args):
    args.backend = args.backend or 'cuda'
    if args.backend not in BACKENDS:
        raise ValueError('条件比較では --backend cuda、pcl、cundt のいずれかを指定してください')
    args.visualization = 'off'
    choose_map = args.experiment and _choose_experiment_axis(args)
    if args.sweep_max_depth is not None:
        args.max_depth = args.sweep_max_depth[0]
    _inputs(args)
    if choose_map:
        from .replay import choose

        choices = {label: pcd for label, pcd in _pcd_choices(MAPS).items() if pcd.resolve() != args.pcd}
        if not choices:
            raise ValueError('比較用の PCD がありません。Web の地図作成で別の統合距離の PCD を作成してください')
        args.sweep_maps = [choices[choose('比較先 PCD（同じ map 座標）', choices)]]
    field, values = _experiment_cases(args)
    if len(set(values)) < 2 or len(set(values)) != len(values):
        raise ValueError('異なる比較条件を2つ以上指定してください')
    if field != 'pcd' and any(not math.isfinite(value) or
                              value <= (args.min_depth if field == 'max_depth' else 0.) for value in values):
        raise ValueError('比較に使う奥行きまたはセル幅が範囲外です')

    timestamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    output = (args.output or (RUNS / f'{timestamp}_experiment_{uuid4().hex[:8]}')).resolve()
    output.mkdir(parents=True, exist_ok=False)
    table = output / 'experiment.csv'
    columns = ('condition', 'outcome', 'map_path', 'map_integration_m', 'map_voxel_m', 'max_depth_m',
               'ndt_resolution_m', 'published', 'attempted', 'accepted', 'accepted_fraction_of_published', 'accepted_hz',
               'max_correction_gap_s', 'scan_points_p50', 'inlier_fraction_p50', 'inlier_rmse_m_p95',
               'geometry_ratio_p50',
               'solve_ms_p95', 'publish_to_result_ms_p95', 'same_frames_as_first', 'status_counts', 'summary')
    print(f'NDT 条件比較（{args.backend}・RViz OFF） · {table}', flush=True)
    baseline_frames = None
    complete = True
    with table.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        stream.flush()
        for index, value in enumerate(values, 1):
            case = argparse.Namespace(**vars(args))
            setattr(case, field, value)
            case.output = output / f'{index:02d}'
            print(f'[{index}/{len(values)}] {field} = {value}', flush=True)
            status, report, frames = _run_validated(case)
            identities = frames.get(case.backend)
            if index == 1:
                baseline_frames = identities.keys() if identities is not None else None
            same_frames = identities is not None and baseline_frames == identities.keys()
            complete &= status == 0 and same_frames
            backend = report['backends'][case.backend]
            counts, quality, latency = (backend.get(key, {}) for key in ('counts', 'quality', 'latency_ms'))
            info = _pcd_metadata(case.pcd)
            writer.writerow(dict(
                condition=index, outcome=report['outcome'], map_path=case.pcd,
                map_integration_m=info.get('integration_distance_m'), map_voxel_m=info.get('voxel_size_m'),
                max_depth_m=case.max_depth, ndt_resolution_m=case.resolution,
                **{key: counts.get(key) for key in ('published', 'attempted', 'accepted')},
                accepted_fraction_of_published=backend.get('accepted_fraction'),
                accepted_hz=backend.get('hz', {}).get('accepted_wall'),
                max_correction_gap_s=backend.get('max_correction_gap_s'),
                scan_points_p50=(quality.get('points') or {}).get('p50'),
                inlier_fraction_p50=(quality.get('inlier_fraction') or {}).get('p50'),
                inlier_rmse_m_p95=(quality.get('inlier_rmse_m') or {}).get('p95'),
                geometry_ratio_p50=(quality.get('geometry_ratio') or {}).get('p50'),
                solve_ms_p95=(latency.get('solve_ms') or {}).get('p95'),
                publish_to_result_ms_p95=(latency.get('publish_to_result_ms') or {}).get('p95'),
                same_frames_as_first=same_frames,
                status_counts=json.dumps(backend.get('status_counts', {})),
                summary=f'{case.output.name}/summary.json'))
            stream.flush()
    if not complete:
        print('未完了の条件または基準と異なる Depth フレームがあります。各条件の summary.json を確認してください。',
              file=sys.stderr)
    print(f'条件比較結果 {table}', flush=True)
    return 0 if complete else 1


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    parser = _parser()
    args = parser.parse_args(argv)
    try:
        if args.from_run is not None:
            if args.map_report is not None or args.pcd_report is not None:
                raise ValueError('--from-run は再生・条件比較に指定してください')
            defaults = _replay_defaults(args.from_run)
            if any(flag == '--odom-topic' or flag.startswith('--odom-topic=') for flag in argv):
                defaults.pop('odom_tum', None)
            parser.set_defaults(**defaults)
            args = parser.parse_args(argv)
        if args.pcd_report is not None:
            from .ndt_map_metrics import pcd_metrics

            if args.bag or args.pcd:
                raise ValueError('--pcd-report には PCD だけを指定してください')
            resolutions = sorted({args.resolution, .25, .35, .50})
            report = pcd_metrics(args.pcd_report, resolutions)
            print(json.dumps(dict(map_path=str(args.pcd_report), metadata=_pcd_metadata(args.pcd_report), **report),
                             ensure_ascii=False, indent=2))
            return 0
        if args.map_report is not None:
            if args.bag or args.pcd:
                raise ValueError('--map-report には保存済み結果ディレクトリだけを指定してください')
            return map_report(args.map_report, args.map_cell_size)
        if args.experiment or any(values is not None for values in
                                  (args.sweep_max_depth, args.sweep_resolution, args.sweep_maps)):
            return experiment(args)
        return run(args)
    except (OSError, ValueError, EOFError, KeyError, TypeError) as error:
        print(f'atd replay ndt: {error}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
