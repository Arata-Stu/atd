"""D455 の 6DoF VO に車体ジャイロ Z のみを加えて平面 SLAM 地図を作成する。"""
import csv
import hashlib
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from atd_processing.gyro_calibration import combine, measure
from .gyro_calibration import results
from .jobs import measure_stage
from .manual_drive_replay import recording
from .store import confined, identifier, read_json

ROOT = Path(__file__).resolve().parents[5]
BIN = Path(os.environ.get('ATD_PLANAR_VO_DIR', ROOT / '.cache/planar_vo/build')) / 'planar_vo_bag'
HELPERS = ROOT / 'apps/web/processing/atd_processing'
SIGMA_RAD = 0.0001
MAX_GAP_S = 0.03


def _candidate(store, key):
    path = confined(results(store), identifier(key) + '.json', exists=False)
    if not path.is_file():
        raise ValueError('保存したジャイロ校正が見つかりません。校正を選び直してください')
    item = read_json(path)
    try:
        data, summary, indices = item['measurement'], item['summary'], item['indices']
        if (item['schema'] != 'atd-gyro-calibration-v1' or item['stationary'] is not True
                or summary['id'] != key or data['coordinate_frame'] != 'base_link' or data['units'] != 'rad/s'
                or not data['frame'] or np.shape(data['rotation']) != (3, 3)
                or not np.isfinite(np.array(data['rotation'], dtype=float)).all()
                or data['serial'] != summary['serial'] or data['source'] != summary['source']
                or not indices or any(type(i) is not int or i < 0 for i in indices)
                or indices != sorted(set(indices))):
            raise ValueError
        stats = combine([data['windows'][i] for i in indices])
        if (stats['issues'] or not stats['count'] or stats != item['stats'] or stats != summary['stats']
                or not math.isfinite(item['bias_rad_s']) or item['bias_rad_s'] != stats['mean'][2]):
            raise ValueError
    except (IndexError, KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError('校正値、静止区間または座標系の記録が不正です。ジャイロ校正をやり直してください') from exc
    return item


def check(store, choice, inputs, defaults):
    if not isinstance(choice, dict) or bool(choice.get('calibration_id')) == (choice.get('stationary_start') is True):
        raise ValueError('冒頭1秒の静止を確認するか、保存したジャイロ校正を選択してください')
    if inputs != defaults:
        raise ValueError('Gyro Z は D455 標準の IR・CameraInfo と base_link のみ対応しています')
    if not BIN.is_file() or not os.access(BIN, os.X_OK):
        raise ValueError('Gyro Z 版 cuVSLAM が見つかりません。ホストで atd dev --build を実行してイメージを更新してください')
    if choice.get('calibration_id'):
        _candidate(store, choice['calibration_id'])


def bias(store, choice, sample, resource):
    """角速度だけで静止と決めず、確認済みの区間または保存済み候補を使う。"""
    first = measure(sample, int(sample['start_ns']), 1)
    key = choice.get('calibration_id')
    if key:
        item = _candidate(store, key)
        selected = item['measurement']
        if not ((resource and selected.get('resource') == resource) or
                (sample.get('serial') and selected.get('serial') == sample['serial'])):
            raise ValueError('校正と記録のカメラ個体が一致しないか不明です。対象 bag で校正してください')
        if (selected['frame'] != first['frame'] or
                not np.allclose(np.asarray(selected['rotation'], dtype=float), first['rotation'], rtol=0, atol=1e-6)):
            raise ValueError('校正と記録のジャイロ座標系・車体への取り付け角が一致しません')
        stats = item['stats']
        source = selected['source']
    else:
        stats = first['stats']
        if choice.get('stationary_start') is not True or stats['issues']:
            raise ValueError('冒頭1秒を校正に使えません。' + '、'.join(stats['issues']) +
                             '。カメラ校正で静止区間を選択してください')
        source = 'bag_start_1s'
    return dict(bias_rad_s=stats['mean'][2], calibration_id=key, calibration_source=source,
                calibration_samples=stats['count'], calibration_asic_c=stats['asic_c'],
                bag_start_asic_c=first['stats']['asic_c'], serial=first['serial'],
                topic=first['topic'], frame=first['frame'], coordinate_frame='base_link',
                sigma_rad=SIGMA_RAD, max_gap_s=MAX_GAP_S)


def _coverage(csv_path):
    total = used = 0
    with csv_path.open() as stream:
        for row in csv.DictReader(stream):
            total += 1
            if row['status'] != ('initializing' if total == 1 else 'ok'):
                raise ValueError('Gyro Z マッピング中に追跡を失いました')
            if row['gyro_used'] not in ('0', '1') or (total == 1 and row['gyro_used'] != '0'):
                raise ValueError('ジャイロの適用記録が不正です')
            used += int(row['gyro_used'] == '1')
    if not used:
        raise ValueError('画像間で有効なジャイロ Z を使えませんでした')
    return dict(image_pairs=total, gyro_intervals=used)


def create(store, task, payload, nvidia, choice):
    source = recording(store, payload['bag'])
    with TemporaryDirectory() as work:
        output = Path(work) / 'gyro.json'
        task.log('記録のジャイロと車体座標への変換、校正値を確認しています')
        task.run(['/usr/bin/python3', str(HELPERS / 'gyro_bag.py'), str(source.directory),
                  'start', '0', '1', str(output)], ros=True)
        sample = read_json(output)
        if 'error' in sample:
            raise ValueError(sample['error'])
        info = bias(store, choice, sample, source.resource)
    task.log(f"車体 Gyro Z バイアス {info['bias_rad_s']:+.8f} rad/s を補正します")
    path = nvidia / 'gyro.csv'
    command = [str(BIN), '--bag', str(source.directory), '--output', str(path),
               '--mode', 'gyro', '--dof', '6', '--gyro-axes', 'z', '--gyro-topic', info['topic'],
               '--ground-constraint', 'true',
               '--raw-output', str(nvidia / 'gyro_raw.csv'), '--bias-rad-s', str(info['bias_rad_s']),
               '--gyro-sigma-rad', str(SIGMA_RAD), '--max-gap-s', str(MAX_GAP_S),
               '--slam', 'planar', '--save-frames', 'true']
    with BIN.open('rb') as stream:
        info['executable_sha256'] = hashlib.file_digest(stream, 'sha256').hexdigest()
    with measure_stage(task, '6DoF＋Gyro Z 地図生成', completed='平面 SLAM 完了（{seconds:.1f} 秒）'):
        task.run(command, ros=True)
    info.update(_coverage(path))
    total, used = info['image_pairs'] - 1, info['gyro_intervals']
    task.log(f"Gyro Z を {used:,} / {total:,} 区間に適用（画像のみ {total-used:,} 区間）。保存画像を作成します")
    task.run(['/usr/bin/python3', str(HELPERS / 'landmark_frames.py'), str(nvidia), str(source.directory)], ros=True)
    if recording(store, payload['bag']).resource != source.resource:
        raise ValueError('マッピング中に入力 bag が変更されました')
    for name in ('poses/odom_poses.tum', 'poses/ground_poses.tum', 'poses/keyframe_pose_optimized.tum',
                 'map_frames/rectified/frames_meta.json', 'cuvslam_map/data.mdb'):
        if not confined(nvidia, name).stat().st_size:
            raise ValueError('Gyro Z 地図の成果物が空です。' + name)
    return command, info
