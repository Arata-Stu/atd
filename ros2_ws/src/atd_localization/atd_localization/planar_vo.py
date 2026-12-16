"""Notebook の同じステレオ bag で平面 VO とジャイロ拘束付き平面 VO を比較する。"""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

from .ndt_replay import _difference, _digest, _errors, _finite, _reference_pose, _stats, read_tum


RUNS = Path('/data/results/runs/planar_vo')
MODES = ('visual', 'gyro')
COLUMNS = ('stamp_ns', 'status', 'x', 'y', 'yaw', 'track_ms', 'gyro_delta_rad', 'gyro_used')


@dataclass(frozen=True)
class Frame:
    stamp: int
    status: str
    pose: tuple[float, float, float] | None
    track_ms: float
    gyro_available: bool
    gyro_used: bool


def _read_frames(path, mode):
    frames = []
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        if not set(COLUMNS).issubset(reader.fieldnames or ()):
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
                elapsed = _finite(row['track_ms'])
                if elapsed < 0 or row['gyro_used'] not in ('0', '1'):
                    raise ValueError('処理時間またはジャイロ使用フラグが不正です')
                delta = _finite(row['gyro_delta_rad']) if row['gyro_delta_rad'] else None
                used = row['gyro_used'] == '1'
                if used and (mode != 'gyro' or delta is None):
                    raise ValueError('ジャイロ拘束の使用と入力が矛盾しています')
            except (TypeError, ValueError) as error:
                raise ValueError(f'{path.name}:{reader.line_num}: {error}') from error
            frames.append(Frame(stamp, status, pose, elapsed, delta is not None, used))
    if not frames:
        raise ValueError(f'{path.name} にステレオ画像の処理結果がありません')
    return frames


def _summary(frames):
    counts = Counter(frame.status for frame in frames)
    return dict(frames=len(frames), ok=counts['ok'], lost=counts['lost'], initializing=counts['initializing'],
                coverage=counts['ok'] / len(frames), track_ms=_stats(f.track_ms for f in frames),
                gyro_available=sum(f.gyro_available for f in frames), gyro_used=sum(f.gyro_used for f in frames),
                gyro_used_ok=sum(f.gyro_used and f.status == 'ok' for f in frames))


def _relative(pose, origin):
    """区間の最初の車体座標系にそろえる。スケールは変更しない。"""
    x, y, angle = origin
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(angle), math.sin(angle)
    return c * dx + s * dy, -s * dx + c * dy, pose[2] - angle


def compare(tracks, reference, max_gap_ns):
    modes = list(tracks)
    errors = {name: [] for name in modes}
    differences = []
    common = segments = matched = anchors = 0
    first = ref_first = None
    if len({len(rows) for rows in tracks.values()}) != 1:
        raise ValueError('方式間で入力フレーム数が一致しません')
    for frames in zip(*tracks.values()):
        stamp = frames[0].stamp
        if any(f.stamp != stamp for f in frames):
            raise ValueError('方式間で入力フレームの時刻が一致しません')
        if any(f.pose is None for f in frames):
            first = ref_first = None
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
            continue
        matched += 1
        # 初回対応は座標合わせ専用。喪失後の再初期化をまたいで誤差を計算しない。
        if ref_first is None:
            ref_first = truth, poses
            anchors += 1
            continue
        relative_truth = _relative(truth, ref_first[0])
        for mode, pose, origin in zip(modes, poses, ref_first[1]):
            errors[mode].append(_difference(_relative(pose, origin), relative_truth))
    return dict(common_ok=common, common_segments=segments,
                visual_gyro_difference=_errors(differences) if len(modes) == 2 else None,
                reference=dict(matched=matched, anchors=anchors,
                               errors={k: _errors(v) for k, v in errors.items()}) if reference else None)


def run(args):
    if min(args.max_gap_s, args.gyro_sigma_rad, args.reference_max_gap) <= 0:
        raise ValueError('ジャイロの標準偏差と各補間の許容間隔は正の値で指定してください')
    reference = read_tum(args.reference_tum) if args.reference_tum else None
    timestamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    output = (args.output or (RUNS / f'{timestamp}_{uuid4().hex[:8]}')).resolve()
    result = dict(schema='atd-planar-vo-v1', outcome='incomplete',
                  bag=str(args.bag.resolve()), bag_metadata_sha256=_digest(args.bag / 'metadata.yaml'),
                  executable=str(args.executable.resolve()), executable_sha256=_digest(args.executable),
                  bias_rad_s=args.bias_rad_s, max_gap_s=args.max_gap_s, gyro_sigma_rad=args.gyro_sigma_rad,
                  reference_tum=str(args.reference_tum.resolve()) if reference else None,
                  reference_sha256=_digest(args.reference_tum) if reference else None,
                  reference_max_gap_s=args.reference_max_gap if reference else None, modes={})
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
            print(f'[{mode}] 再生開始 · ログ {log}', flush=True)
            with log.open('x', encoding='utf-8') as stream:
                code = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT).returncode
            if code:
                raise ValueError(f'{mode} 再生の終了コード {code}。{log} を確認してください')
            tracks[mode] = _read_frames(path, mode)
            stats = result['modes'][mode] = _summary(tracks[mode])
            print(f'[{mode}] 追跡 {stats["ok"]}/{stats["frames"]} · 喪失 {stats["lost"]} '
                  f'· 処理時間 p95 {stats["track_ms"]["p95"]:.2f} ms · ジャイロ使用 {stats["gyro_used"]} 件')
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True, help='metadata.yaml を含む bag ディレクトリ')
    parser.add_argument('--executable', type=Path, required=True, help='ビルド済みの評価用実行ファイル')
    parser.add_argument('--mode', choices=('both', *MODES), default='both')
    parser.add_argument('--output', type=Path, help='結果を保存する新規ディレクトリ')
    parser.add_argument('--bias-rad-s', type=_finite, default=0., help='車体 z 軸のジャイロバイアス [rad/s]')
    parser.add_argument('--max-gap-s', type=_finite, default=.03, help='ジャイロの許容観測間隔 [s]')
    parser.add_argument('--gyro-sigma-rad', type=_finite, default=.01, help='ジャイロの回転角拘束の標準偏差 [rad]')
    parser.add_argument('--reference-tum', type=Path, help='同じ時刻系の独立した base_link の参照軌跡')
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
