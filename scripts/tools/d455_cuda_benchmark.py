#!/usr/bin/env python3
"""D455 SDK フレームの明示コピーと CUDA 直参照を比較する。"""

import argparse
from datetime import datetime, timedelta, timezone
from itertools import pairwise
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'ros2_ws/src/atd_sensors/src/d455_cuda_benchmark.cu'
NVCC = Path('/usr/local/cuda-13.2/bin/nvcc')
METRICS = ('complete_ms', 'kernel_ms')
PATHS = ('compare', 'interleaved', 'copy')


def percentiles(values):
    ordered = sorted(values)
    # Nearest rank. Keep full precision when calculating paired differences.
    return {
        f'p{p}': round(ordered[(p * len(ordered) + 99) // 100 - 1], 6)
        for p in (50, 95, 99)
    }


def latency(samples, path):
    return {
        metric: percentiles(sample[path][metric] for sample in samples)
        for metric in METRICS
    }


def paired_delta(samples):
    return percentiles(sample['copy']['complete_ms'] - sample['mapped']['complete_ms']
                       for sample in samples) if samples else None


def summarize(report):
    if report['schema_version'] != 1 or report['path'] not in PATHS:
        raise ValueError('対応していない計測形式です')
    samples = report['samples']
    span = report['arrival_span_seconds']
    if len(samples) != report['requested_pairs'] or len(samples) < 2 or not math.isfinite(span) or span <= 0:
        raise ValueError('計測区間またはサンプル数が不正です')
    compare = report['path'] == 'compare'
    interleaved = report['path'] == 'interleaved'
    if interleaved and len(samples) % 4:
        raise ValueError('interleaved の計測組数は4の倍数が必要です')
    if not report['copy_verified']:
        raise ValueError('明示コピー経路の CUDA 出力が検証されていません')
    copies = []
    mapped_samples = []
    mapped_attempts = 0
    coverage = dict(infra1=0, infra2=0)
    for index, sample in enumerate(samples):
        run_copy = not interleaved or index % 4 in (0, 3)
        check_mapping = compare or not run_copy
        if (sample['copy'] is not None) != run_copy:
            raise ValueError('計測順と明示コピー経路のデータが一致しません')
        if run_copy:
            copies.append(sample)
        available = sample['mapped_available']
        has_mapped_timing = sample['mapped'] is not None
        if check_mapping:
            if not isinstance(available, list) or len(available) != 2 or any(type(x) is not bool for x in available):
                raise ValueError('左右 IR の GPU ポインタ確認結果がありません')
            for eye, mapped in zip(coverage, available):
                coverage[eye] += mapped
            mapped_attempts += 1
        elif available is not None:
            raise ValueError('GPU ポインタ確認結果が計測順と一致しません')
        if has_mapped_timing != (check_mapping and all(available)):
            raise ValueError('GPU ポインタ確認結果と直参照の計測が一致しません')
        if has_mapped_timing:
            mapped_samples.append(sample)
        for timing in (sample['copy'], sample['mapped']):
            if timing is not None and any(not math.isfinite(timing[m]) or timing[m] < 0 for m in METRICS):
                raise ValueError('CUDA の計測時間が不正です')
    if mapped_samples and not report['mapped_verified']:
        raise ValueError('直参照経路の CUDA 出力が検証されていません')
    status = 'copy_only'
    if mapped_attempts:
        if len(mapped_samples) == mapped_attempts:
            status = 'complete'
        else:
            status = 'partial_mapping' if mapped_samples else 'no_mapping'
    gaps = {}
    for index, eye in enumerate(coverage):
        steps = [b['frame_numbers'][index] - a['frame_numbers'][index] for a, b in pairwise(samples)]
        gaps[eye] = dict(skipped=sum(max(0, step - 1) for step in steps),
                         non_increasing=sum(step <= 0 for step in steps))
    payload = report['payload_bytes_per_pair']
    result = {key: value for key, value in report.items() if key != 'samples'}
    result.update(
        status=status, pairs=len(samples), sdk_pairs_per_second=round((len(samples) - 1) / span, 3),
        sdk_frame_number_gaps=gaps, copy_all=latency(copies, 'copy'),
        mapped_frames=coverage if mapped_attempts else None, paired_samples=len(mapped_samples) if compare else 0,
        explicit_upload_bytes_per_pair={'copy': payload, 'mapped': 0 if mapped_samples else None},
    )
    if interleaved:
        result['interleaved'] = dict(
            copy_samples=len(copies), mapped_attempts=mapped_attempts, mapped_samples=len(mapped_samples),
            mapped=latency(mapped_samples, 'mapped') if mapped_samples else None,
        )
    if compare and mapped_samples:
        copy_first = [sample for sample in mapped_samples if sample['copy_first']]
        mapped_first = [sample for sample in mapped_samples if not sample['copy_first']]
        result['paired'] = dict(
            copy=latency(mapped_samples, 'copy'), mapped=latency(mapped_samples, 'mapped'),
            copy_minus_mapped_complete_ms=paired_delta(mapped_samples),
            delta_when_copy_first_ms=paired_delta(copy_first),
            delta_when_mapped_first_ms=paired_delta(mapped_first),
            first_on_pair=dict(
                copy=latency(copy_first, 'copy') if copy_first else None,
                mapped=latency(mapped_first, 'mapped') if mapped_first else None,
            ),
        )
    return result


def write_json(value, stream):
    print(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), file=stream)


def run(args):
    mode = os.environ.get('ATD_REALSENSE_CUDA_MODE')
    if platform.system() != 'Linux' or platform.machine() != 'aarch64' or mode not in ('cuda', 'zero-copy'):
        raise ValueError('Jetson ATD コンテナ（SDK CUDA または zero-copy）内で実行してください')
    if args.path != 'copy' and mode != 'zero-copy':
        raise ValueError('compare と interleaved は zero-copy コンテナで実行してください')
    if not args.serial.strip() or not 1 <= args.warmup <= 5400 or not 2 <= args.pairs <= 54000:
        raise ValueError('D455 の serial、warmup 1～5400組、pairs 2～54000組を指定してください')
    if args.path == 'interleaved' and args.pairs % 4:
        raise ValueError('interleaved の計測組数は4の倍数を指定してください')
    if not NVCC.is_file():
        raise ValueError(f'CUDA コンパイラがありません: {NVCC}')

    args.output_root.mkdir(parents=True, exist_ok=True)
    prefix = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S_') + f'{mode}-{args.path}-'
    output = Path(tempfile.mkdtemp(prefix=prefix, dir=args.output_root))
    print(f'保存先 {output}', file=sys.stderr, flush=True)
    raw = output / 'samples.json'
    with tempfile.TemporaryDirectory(prefix='atd-d455-cuda-') as build, (output / 'run.log').open('x') as log:
        binary = Path(build) / 'benchmark'
        subprocess.run([
            str(NVCC), '-std=c++17', '-O3', '-arch=sm_87', '-I/usr/local/include',
            str(SOURCE), '-L/usr/local/lib', '-lrealsense2', '-o', str(binary),
        ], check=True, stdout=log, stderr=log)
        with raw.open('x') as stream:
            subprocess.run([str(binary), args.serial, str(args.warmup), str(args.pairs), args.path],
                           check=True, stdout=stream, stderr=log)
    result = summarize(json.loads(raw.read_text()))
    with (output / 'summary.json').open('x') as stream:
        write_json(result, stream)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    measure = commands.add_parser('run', help='Jetson と D455 で計測')
    measure.add_argument('--serial', required=True, help='試験する D455 のシリアル番号')
    measure.add_argument('--pairs', type=int, default=2700, help='計測するステレオ組数（既定2700）')
    measure.add_argument('--warmup', type=int, default=450, help='ウォームアップの組数（既定450）')
    measure.add_argument('--path', choices=PATHS, default='compare',
                         help='compare は同一組で両経路、interleaved は1組に1経路、copy は明示コピーのみ')
    measure.add_argument('--output-root', type=Path, default=Path('/data/results/runs/d455_cuda_benchmark'))
    offline = commands.add_parser('summarize', help='保存済み samples.json をオフラインで再集計')
    offline.add_argument('samples', type=Path)
    args = parser.parse_args(argv)
    try:
        result = run(args) if args.command == 'run' else summarize(json.loads(args.samples.read_text()))
        write_json(result, sys.stdout)
    except (OSError, ValueError, KeyError, TypeError, subprocess.CalledProcessError) as error:
        print(f'D455 CUDA benchmark: {error}', file=sys.stderr)
        return 1
    return 2 if result['status'] in ('partial_mapping', 'no_mapping') else 0


if __name__ == '__main__':
    sys.exit(main())
