"""Notebook の同じステレオ bag で 3 / 6 DoF VO のジャイロ拘束の有無を比較する。"""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from time import perf_counter
from uuid import uuid4

from .ndt_replay import _difference, _digest, _errors, _finite, _reference_pose, _stats, _wrapped, read_tum


BAGS = Path('/data/record/rosbags')
RUNS = Path('/data/results/runs/planar_vo')
EXECUTABLE = Path(os.environ.get('ATD_PLANAR_VO_DIR', '/workspaces/atd/.cache/planar_vo/build')) / 'planar_vo_bag'
MODES = ('visual', 'gyro')
COLUMNS = ('stamp_ns', 'status', 'x', 'y', 'yaw', 'track_ms', 'gyro_delta_rad', 'gyro_used')
SPATIAL_COLUMNS = ('z', 'qx', 'qy', 'qz', 'qw')


@dataclass(frozen=True)
class Frame:
    stamp: int
    status: str
    pose: tuple[float, float, float] | None
    track_ms: float
    gyro_delta_rad: float | None
    gyro_used: bool
    z_roll_pitch: tuple[float, float, float] | None = None


def _height_and_tilt(row, pose):
    if pose is None:
        if any(row[k] != '' for k in ('x', 'y', 'yaw', *SPATIAL_COLUMNS)):
            raise ValueError('追跡未成立時の位置・姿勢は空欄にしてください')
        return None
    z, *q = (_finite(row[k]) for k in SPATIAL_COLUMNS)
    norm = math.hypot(*q)
    if abs(norm - 1.) > 1e-4:
        raise ValueError('姿勢の四元数が正規化されていません')
    qx, qy, qz, qw = (v / norm for v in q)
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    if abs(_wrapped(yaw - pose[2])) > 1e-4:
        raise ValueError('四元数とヨー角が一致しません')
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1., min(1., 2 * (qw * qy - qz * qx))))
    return z, roll, pitch


def _read_frames(path, mode, dof=3):
    frames = []
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        required = COLUMNS + SPATIAL_COLUMNS if dof == 6 else COLUMNS
        if not set(required).issubset(reader.fieldnames or ()):
            raise ValueError(f'{path.name} に必要な列がありません')
        for row in reader:
            try:
                stamp = int(row['stamp_ns'])
                if stamp <= 0 or (frames and stamp <= frames[-1].stamp):
                    raise ValueError('時刻は正で厳密な昇順が必要です')
                status = row['status']
                if status not in ('ok', 'lost', 'initializing'):
                    raise ValueError(f'未知の追跡状態 {status}')
                pose = tuple(_finite(row[k]) for k in ('x', 'y', 'yaw')) if status == 'ok' else None
                extra = _height_and_tilt(row, pose) if dof == 6 else None
                elapsed = _finite(row['track_ms'])
                if elapsed < 0 or row['gyro_used'] not in ('0', '1'):
                    raise ValueError('処理時間またはジャイロ使用フラグが不正です')
                delta = _finite(row['gyro_delta_rad']) if row['gyro_delta_rad'] else None
                used = row['gyro_used'] == '1'
                if used and (mode != 'gyro' or delta is None):
                    raise ValueError('ジャイロ拘束の使用と入力が矛盾しています')
            except (TypeError, ValueError) as error:
                raise ValueError(f'{path.name}:{reader.line_num}: {error}') from error
            frames.append(Frame(stamp, status, pose, elapsed, delta, used, extra))
    if not frames:
        raise ValueError(f'{path.name} にステレオ画像の処理結果がありません')
    return frames


def _validate_ground_constraint(mode, raw, constrained):
    """同じ 6DoF 推定から得た平面拘束前後の時系列を照合する。"""
    if len(raw) != len(constrained):
        raise ValueError(f'{mode} 平面拘束前後のフレーム数が一致しません')
    for number, (before, after) in enumerate(zip(raw, constrained), start=2):
        for field in ('stamp', 'status', 'track_ms', 'gyro_delta_rad', 'gyro_used'):
            if getattr(before, field) != getattr(after, field):
                raise ValueError(f'{mode} CSV {number} 行目で平面拘束前後の {field} が一致しません')
        if after.status == 'ok' and any(abs(value) > 1e-4 for value in after.z_roll_pitch):
            raise ValueError(f'{mode}.csv:{number}: 平面拘束後の Z [m]・ロール・ピッチ [rad] が許容範囲外です')


def _summary(frames, elapsed_s):
    counts = Counter(frame.status for frame in frames)
    used_ok = sum(f.gyro_used and f.status == 'ok' for f in frames)
    first = previous = None
    segments = 0
    length = length_3d = 0.
    # 各連続区間の先頭からの高さ・ロール・ピッチの変化。絶対誤差ではない。
    excursion = None
    peaks = (0., 0., 0.)
    for frame in frames:
        if frame.pose is None:
            previous = None
            continue
        if previous is None:
            segments += 1
            first = frame
        else:
            step = math.dist(frame.pose[:2], previous.pose[:2])
            length += step
            if frame.z_roll_pitch is not None:
                length_3d += math.hypot(step, frame.z_roll_pitch[0] - previous.z_roll_pitch[0])
        if frame.z_roll_pitch is not None:
            z, roll, pitch = frame.z_roll_pitch
            z0, roll0, pitch0 = first.z_roll_pitch
            excursion = (z - z0, math.degrees(_wrapped(roll - roll0)), math.degrees(_wrapped(pitch - pitch0)))
            peaks = tuple(max(peak, abs(value)) for peak, value in zip(peaks, excursion))
        previous = frame
    # 同じ場所で記録を開始・終了した保証はない。途切れた軌跡をつなげない。
    endpoint = (_difference(previous.pose, first.pose)
                if segments == 1 and previous and not counts['lost'] else None)
    spatial = {}
    if excursion is not None:
        dz, droll, dpitch = excursion if endpoint else (None, None, None)
        spatial = dict(path_length_3d_m=length_3d, endpoint_z_m=dz, endpoint_roll_deg=droll,
                       endpoint_pitch_deg=dpitch, max_abs_z_m=peaks[0], max_abs_roll_deg=peaks[1],
                       max_abs_pitch_deg=peaks[2])
    return dict(frames=len(frames), ok=counts['ok'], lost=counts['lost'], initializing=counts['initializing'],
                coverage=counts['ok'] / len(frames), track_ms=_stats(f.track_ms for f in frames),
                wall_elapsed_s=elapsed_s, throughput_hz=len(frames) / elapsed_s,
                tracked_segments=segments, path_length_m=length,
                endpoint_xy_m=endpoint[0] if endpoint else None,
                endpoint_yaw_deg=endpoint[1] if endpoint else None,
                gyro_available=sum(f.gyro_delta_rad is not None for f in frames),
                gyro_used=sum(f.gyro_used for f in frames),
                gyro_used_ok=used_ok, gyro_coverage=used_ok / counts['ok'] if counts['ok'] else None,
                **spatial)


def _relative(pose, origin):
    """区間の最初の車体座標系にそろえる。スケールは変更しない。"""
    x, y, angle = origin
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(angle), math.sin(angle)
    return c * dx + s * dy, -s * dx + c * dy, pose[2] - angle


def _reference_summary(modes, segments):
    """連続した対応区間ごとに初回を合わせ、隣接フレームの RPE と終端誤差を集計する。"""
    distance = sum(math.dist(a[0][:2], b[0][:2]) for segment in segments
                   for a, b in zip(segment, segment[1:]))
    errors, rpe, drift = {}, {}, {}
    for index, mode in enumerate(modes):
        absolute, steps = [], []
        end_xy = end_yaw = 0.
        for segment in segments:
            truth_start, starts = segment[0]
            for (previous_truth, previous), (truth, poses) in zip(segment, segment[1:]):
                absolute.append(_difference(_relative(poses[index], starts[index]),
                                            _relative(truth, truth_start)))
                steps.append(_difference(_relative(poses[index], previous[index]),
                                         _relative(truth, previous_truth)))
            if len(segment) > 1:
                end_xy += absolute[-1][0]
                end_yaw += absolute[-1][1]
        errors[mode] = _errors(absolute)
        rpe[mode] = _errors(steps)
        drift[mode] = dict(xy_pct=100 * end_xy / distance, yaw_deg_per_m=end_yaw / distance) if distance else None
    return dict(matched=sum(map(len, segments)), anchors=len(segments), distance_m=distance,
                errors=errors, rpe=rpe, drift=drift)


def compare(tracks, reference, max_gap_ns):
    modes = list(tracks)
    differences = []
    reference_segments = []
    common = segments = 0
    first = ref_segment = None
    if len({len(rows) for rows in tracks.values()}) != 1:
        raise ValueError('方式間で入力フレーム数が一致しません')
    for frames in zip(*tracks.values()):
        stamp = frames[0].stamp
        if any(f.stamp != stamp for f in frames):
            raise ValueError('方式間で入力フレームの時刻が一致しません')
        if any(f.pose is None for f in frames):
            first = ref_segment = None
            continue
        common += 1
        poses = [f.pose for f in frames]
        if first is None:
            first = poses
            segments += 1
        elif len(modes) == 2:
            differences.append(_difference(*(_relative(p, origin) for p, origin in zip(poses, first))))
        if reference is None:
            continue
        truth = _reference_pose(reference, stamp, max_gap_ns)
        if truth is None:
            ref_segment = None
            continue
        if ref_segment is None:
            ref_segment = []
            reference_segments.append(ref_segment)
        ref_segment.append((truth, poses))
    return dict(common_ok=common, common_segments=segments,
                visual_gyro_difference=_errors(differences) if len(modes) == 2 else None,
                reference=_reference_summary(modes, reference_segments) if reference else None)


def _bag_directory(bag):
    if bag is None:
        if not sys.stdin.isatty():
            raise ValueError('非対話端末では --bag で記録を指定してください')
        from .replay import choose

        bag = Path(choose('rosbag', [str(p.parent.relative_to(BAGS))
                                     for p in BAGS.rglob('metadata.yaml') if p.is_file()]))
    directory = (BAGS / bag).resolve()
    if (directory / 'metadata.yaml').is_file():
        return directory
    children = [p.parent for p in directory.glob('*/metadata.yaml') if p.is_file()]
    if len(children) == 1:
        return children[0].resolve()
    raise ValueError(f'{directory} 直下または子ディレクトリにある bag を一つに特定できません。'
                     'metadata.yaml を含むディレクトリを指定してください')


def run(args):
    if min(args.max_gap_s, args.gyro_sigma_rad, args.reference_max_gap) <= 0:
        raise ValueError('ジャイロの標準偏差と各補間の許容間隔は正の値で指定してください')
    if args.ground_constraint and args.dof != 6:
        raise ValueError('--ground-constraint は --dof 6 と組み合わせて指定してください')
    if args.gyro_axes == 'xyz' and (args.dof != 6 or args.mode == 'visual'):
        raise ValueError('--gyro-axes xyz は --dof 6 と --mode gyro または both の組み合わせで指定してください')
    if args.gyro_axes != 'xyz' and (args.bias_x_rad_s or args.bias_y_rad_s):
        raise ValueError('x・y 軸のバイアス補正には --gyro-axes xyz を指定してください')
    bag = _bag_directory(args.bag)
    if not args.executable.is_file() or not os.access(args.executable, os.X_OK):
        raise ValueError(f'{args.executable} を実行できません。ホストで atd dev --build を実行してイメージを更新してください')
    reference = read_tum(args.reference_tum) if args.reference_tum else None
    timestamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    output = (args.output or (RUNS / f'{timestamp}_{uuid4().hex[:8]}')).resolve()
    result = dict(schema='atd-planar-vo-v1', outcome='incomplete', dof=args.dof,
                  ground_constraint=args.ground_constraint,
                  bag=str(bag), bag_metadata_sha256=_digest(bag / 'metadata.yaml'),
                  executable=str(args.executable.resolve()), executable_sha256=_digest(args.executable),
                  gyro_axes=args.gyro_axes, bias_x_rad_s=args.bias_x_rad_s, bias_y_rad_s=args.bias_y_rad_s,
                  bias_rad_s=args.bias_rad_s, max_gap_s=args.max_gap_s, gyro_sigma_rad=args.gyro_sigma_rad,
                  reference_tum=str(args.reference_tum.resolve()) if reference else None,
                  reference_sha256=_digest(args.reference_tum) if reference else None,
                  reference_max_gap_s=args.reference_max_gap if reference else None, modes={})
    if args.ground_constraint:
        result['raw_modes'] = {}
    output.mkdir(parents=True, exist_ok=False)
    print(f'保存先 {output}', flush=True)
    tracks = {}
    issues = []
    try:
        for mode in MODES if args.mode == 'both' else (args.mode,):
            path = output / f'{mode}.csv'
            log = output / f'{mode}.log'
            command = [result['executable'], '--bag', result['bag'], '--mode', mode, '--output', str(path),
                       '--bias-rad-s', str(args.bias_rad_s), '--max-gap-s', str(args.max_gap_s),
                       '--gyro-sigma-rad', str(args.gyro_sigma_rad)]
            if args.dof == 6:
                command.extend(['--dof', '6'])
            if args.ground_constraint:
                raw_path = output / f'{mode}_raw.csv'
                command.extend(['--ground-constraint', 'true', '--raw-output', str(raw_path)])
            if args.gyro_axes == 'xyz' and mode == 'gyro':
                command.extend(['--gyro-axes', 'xyz', '--bias-x-rad-s', str(args.bias_x_rad_s),
                                '--bias-y-rad-s', str(args.bias_y_rad_s)])
            print(f'[{mode}] {args.dof}DoF 再生開始 · ログ {log}', flush=True)
            with log.open('x', encoding='utf-8') as stream:
                start = perf_counter()
                code = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT).returncode
                elapsed_s = perf_counter() - start
            if code:
                raise ValueError(f'{mode} 再生の終了コード {code}。{log} を確認してください')
            tracks[mode] = _read_frames(path, mode, args.dof)
            if args.ground_constraint:
                raw = _read_frames(raw_path, mode, args.dof)
                _validate_ground_constraint(mode, raw, tracks[mode])
                result['raw_modes'][mode] = _summary(raw, elapsed_s)
                print(f'[{mode}] 平面拘束前の 6DoF 軌跡 {raw_path}', flush=True)
            stats = result['modes'][mode] = _summary(tracks[mode], elapsed_s)
            print(f'[{mode}] 追跡 {stats["ok"]}/{stats["frames"]} · 喪失 {stats["lost"]} '
                  f'· 処理時間 p95 {stats["track_ms"]["p95"]:.2f} ms · 実効 {stats["throughput_hz"]:.2f} Hz '
                  f'· ジャイロ使用 {stats["gyro_used"]} 件 · XY 経路長 {stats["path_length_m"]:.3f} m', flush=True)
            if 'path_length_3d_m' in stats:
                print(f'[{mode}] 3D 経路長 {stats["path_length_3d_m"]:.3f} m · 区間先頭からの最大変化 '
                      f'Z {stats["max_abs_z_m"]:.3f} m · ロール {stats["max_abs_roll_deg"]:.2f} 度 '
                      f'· ピッチ {stats["max_abs_pitch_deg"]:.2f} 度', flush=True)
            if stats['endpoint_xy_m'] is not None:
                print(f'[{mode}] 始終差 {stats["endpoint_xy_m"]:.3f} m · {stats["endpoint_yaw_deg"]:.2f} 度'
                      '（参照軌跡との誤差ではありません）', flush=True)
            if mode == 'gyro' and not stats['gyro_used_ok']:
                issues.append('追跡成功時にジャイロ拘束が一度も使用されていません')
        comparison = result['comparison'] = compare(tracks, reference, round(args.reference_max_gap * 1e9))
        if comparison['common_ok'] <= comparison['common_segments']:
            issues.append('連続して追跡に成功した共通フレームがありません')
        if reference:
            for mode, errors in comparison['reference']['errors'].items():
                if not errors['pairs']:
                    issues.append('位置合わせ後に参照軌跡と比較できる共通フレームがありません')
                    break
                print(f'[{mode}] 参照軌跡との比較 {errors["pairs"]} 件 · XY RMSE {errors["xy_m"]["rmse"]:.4f} m '
                      f'· ヨー角 RMSE {errors["yaw_deg"]["rmse"]:.3f} 度')
        if not issues:
            result['outcome'] = 'completed'
    except (OSError, ValueError, csv.Error) as error:
        issues.append(str(error))
    for message in issues:
        print(message, file=sys.stderr)
    result['issues'] = issues
    summary = output / 'summary.json'
    summary.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + '\n', encoding='utf-8')
    print(f'比較結果 {summary}')
    return int(bool(issues))


def main(argv=None):
    parser = argparse.ArgumentParser(prog='atd replay planar-vo', description=__doc__)
    parser.add_argument('--bag', type=Path, help=f'絶対パスまたは {BAGS} からの相対パス。省略すると対話選択')
    parser.add_argument('--executable', type=Path, default=EXECUTABLE, help=f'評価用実行ファイル（既定 {EXECUTABLE}）')
    parser.add_argument('--mode', choices=('both', *MODES), default='both', help='既定は両方式を順に比較')
    parser.add_argument('--dof', type=int, choices=(3, 6), default=3, help='3 は平面拘束（既定）、6 は全自由度')
    parser.add_argument('--ground-constraint', action='store_true',
                        help='6DoF 推定後に cuVSLAM の平面拘束を適用し、拘束前の軌跡も *_raw.csv に保存')
    parser.add_argument('--output', type=Path, help='結果を保存する新規ディレクトリ')
    parser.add_argument('--gyro-axes', choices=('z', 'xyz'), default='z',
                        help='ジャイロ拘束の車体軸。既定は z、xyz は 6DoF の gyro / both 用')
    parser.add_argument('--bias-x-rad-s', type=_finite, default=0., help='車体 x 軸のジャイロバイアス [rad/s]（xyz 用）')
    parser.add_argument('--bias-y-rad-s', type=_finite, default=0., help='車体 y 軸のジャイロバイアス [rad/s]（xyz 用）')
    parser.add_argument('--bias-rad-s', type=_finite, default=0., help='車体 z 軸のジャイロバイアス [rad/s]')
    parser.add_argument('--max-gap-s', type=_finite, default=.03, help='ジャイロの許容観測間隔 [s]')
    parser.add_argument('--gyro-sigma-rad', type=_finite, default=.01, help='ジャイロの回転角拘束の標準偏差 [rad]')
    parser.add_argument('--reference-tum', type=Path, help='同じ時刻系の独立した base_link の参照軌跡（XY・ヨー角で比較）')
    parser.add_argument('--reference-max-gap', type=_finite, default=.2, help='参照軌跡の許容補間間隔 [s]')
    try:
        return run(parser.parse_args(argv))
    except (OSError, ValueError) as error:
        print(f'planar_vo: {error}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
