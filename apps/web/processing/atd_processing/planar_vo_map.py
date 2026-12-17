"""D455 の記録 Depth を、保存した 3DoF / 6DoF VO の姿勢で統合する。"""
import argparse
import csv
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from uuid import uuid4

import numpy as np

from . import realsense_map_depth as rd
from .dense_pointcloud import export_pointcloud

RUNS = Path('/data/results/runs')
MAPS = Path('/data/results/maps')
SENSOR = rd.DEPTH_SENSOR
EXTRA_6DOF = ('z', 'qx', 'qy', 'qz', 'qw')


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + '\n', encoding='utf-8')


def _read_pose(row, dof):
    keys = ('x', 'y', 'yaw') + (EXTRA_6DOF if dof == 6 else ())
    if not all(row.get(key) for key in keys):
        raise ValueError('姿勢の値が不足しています')
    pose = tuple(float(row[key]) for key in keys)
    if not all(map(math.isfinite, pose)):
        raise ValueError('姿勢が非有限値です')
    if dof == 3:
        return pose
    x, y, yaw, z, *q = pose
    norm = math.hypot(*q)
    if abs(norm - 1.) > 1e-4:
        raise ValueError('姿勢の四元数のノルムが不正です')
    tum = (x, y, z, *(v / norm for v in q))
    rotation = rd.rigid_matrix(*tum)
    if abs(math.remainder(math.atan2(rotation[1, 0], rotation[0, 0]) - yaw, math.tau)) > 1e-4:
        raise ValueError('姿勢の yaw と四元数が一致しません')
    return tum


def read_track(path, stats, dof=3):
    if dof not in (3, 6):
        raise ValueError('姿勢の自由度は 3 または 6 が必要です')
    track = {}
    last = 0
    initializing = 0
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        extra = set(EXTRA_6DOF).intersection(reader.fieldnames or ())
        if len(extra) != (len(EXTRA_6DOF) if dof == 6 else 0):
            raise ValueError('CSV の姿勢の列と summary.json の自由度が一致しません')
        for row in reader:
            t = int(row['stamp_ns'])
            if t <= last:
                raise ValueError('姿勢の時刻が逆行または重複しています')
            last = t
            if row['status'] == 'initializing' and not track:
                if dof == 6 and any(row[key] != '' for key in EXTRA_6DOF):
                    raise ValueError('初期化中の 6DoF の姿勢は空欄にしてください')
                initializing += 1
                continue
            if row['status'] != 'ok':
                raise ValueError('追跡喪失・再初期化をまたいで点群を結合できません')
            track[t] = _read_pose(row, dof)
    if (not track or len(track) != stats['ok'] or stats['lost']
            or initializing != stats['initializing'] or stats['frames'] != len(track) + initializing):
        raise ValueError(f'{path.name} と summary.json の成功件数または喪失件数を確認してください')
    return track


def select_stamps(tracks, keyframes, bag_hash):
    first = list(next(iter(tracks.values())))
    if any(list(track) != first for track in tracks.values()):
        raise ValueError('方式ごとの画像時刻が一致しません')
    if not keyframes:
        return set(first), None
    root = MAPS / keyframes
    source = read_json(root / 'mapping.json')['source']
    if source['metadata_sha256'] != bag_hash:
        raise ValueError('キーフレームと VO の bag が異なります')
    frames = root / 'nvidia/map_frames/rectified/frames_meta.json'
    meta = read_json(frames)
    cameras = meta['camera_params_id_to_camera_params']
    selected = set()
    for image in meta['keyframes_metadata']:
        camera = cameras[str(image.get('camera_params_id', 0))]
        if camera['sensor_meta_data']['sensor_name'] != rd.LEFT_SENSOR:
            continue
        # ATD の保存ファイル名には header.stamp の ns が残っている。
        stamp = int(Path(image['image_name']).stem)
        if stamp in selected or stamp // 1000 != int(image['timestamp_microseconds']):
            raise ValueError('保存キーフレームの時刻が不正です')
        selected.add(stamp)
    if not selected:
        raise ValueError('左 IR のキーフレームがありません')
    return selected.intersection(first), dict(path=str(frames), sha256=digest(frames), count=len(selected))


def tum_pose(pose):
    if len(pose) == 7:
        return pose
    x, y, yaw = pose
    return x, y, 0, 0, 0, math.sin(yaw/2), math.cos(yaw/2)


def world_from_base(pose):
    if len(pose) == 7:
        return rd.rigid_matrix(*pose)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0., x], [s, c, 0., y], [0., 0., 1., 0.], [0., 0., 0., 1.]])


def stage(bag, stamps, folder):
    """同じ ns に有効な姿勢を持つ画像だけを一度ずつ PNG に変換する。"""
    import cv2
    import yaml

    storage = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']['storage_identifier']
    images, infos, lookup = rd.depth_inputs(bag, 'base_link', storage)
    if len(set(infos.values())) != 1:
        raise ValueError('収録中に Depth の校正値が変化しています')
    info = next(iter(infos.values()))
    optical, width, height, projection = info
    if not optical or optical == 'base_link':
        raise ValueError('Depth 光学フレームが不正です')
    base_from_depth = lookup(optical)
    camera = dict(sensor_meta_data=dict(sensor_type='CAMERA', sensor_name=SENSOR,
                                        sensor_to_vehicle_transform=rd._pose_json(base_from_depth, cv2.Rodrigues)),
                  calibration_parameters=dict(image_width=width, image_height=height,
                                              projection_matrix=dict(data=projection)))
    for key in ('rectified', 'depth'):
        (folder / key / SENSOR).mkdir(parents=True)
    # fuse_cusfm の色レイヤー用。PCD は XYZ のみ。
    black = np.zeros((height, width, 3), dtype=np.uint8)
    selected = []
    last = 0
    for image in images:
        t = rd.stamp_ns(image.header)
        if t not in stamps:
            continue
        if t <= last:
            raise ValueError('Depth の時刻が逆行または重複しています')
        last = t
        depth = rd.depth_mm(image, info)
        if not depth.any():
            continue
        name = f'{SENSOR}/{t}.png'
        for key, array in (('rectified', black), ('depth', depth)):
            if not cv2.imwrite(str(folder / key / name), array):
                raise OSError(f'PNG を作成できません: {name}')
        selected.append(t)
    if len(selected) < 2:
        raise ValueError('姿勢と同時刻の有効な Depth が不足しています')
    return selected, base_from_depth, camera


def fuse(work, dest, track, selected, base_from_depth, camera, distance):
    import cv2

    frames = [dict(timestamp_microseconds=str(t // 1000), image_name=f'{SENSOR}/{t}.png',
                   camera_params_id='0', camera_to_world=rd._pose_json(
                       world_from_base(track[t]) @ base_from_depth, cv2.Rodrigues)) for t in selected]
    dest.mkdir()
    # 各方式で共通の PNG だけを共有し、Nvblox が生成するファイルは分ける。
    shutil.copytree(work / 'images', work / dest.name / 'map_frames', copy_function=os.link)
    run = work / dest.name
    metadata = run / 'map_frames/rectified/frames_meta.json'
    save(metadata, dict(camera_params_id_to_camera_params={'0': camera}, keyframes_metadata=frames))
    (run / 'poses').mkdir()
    with (run / 'poses/keyframe_pose_optimized.tum').open('w') as stream:
        for t in selected:
            print(f'{t // 10**9}.{t % 10**9:09d}', *tum_pose(track[t]), file=stream)
    # Isaac Mapping の初回統合と同じ引数。床面で再整列する 2 回目の占有地図は
    # 6DoF の高さ・姿勢の比較に使えないため、未補正のメッシュのみを取得する。
    heights = [tum_pose(track[t])[2] for t in selected]
    low, high = min(heights) - 2., max(heights) + 2.
    mesh = run / 'mesh_before_adjustment.ply'
    command = [
        'ros2', 'run', 'nvblox_ros', 'fuse_cusfm',
        f'--save_2d_occupancy_map_path={run}/occupancy_map_before_adjustment',
        f'--color_image_dir={metadata.parent}', f'--frames_meta_file={metadata}',
        f'--depth_image_dir={run}/map_frames/depth', f'--mesh_output_path={mesh}',
        f'--projective_integrator_max_integration_distance_m={distance}', '--use_2d_esdf_mode',
        f'--ground_points_candidates_min_z_m={low}', '--slice_height_above_plane_m=0.3',
        '--slice_height_thickness_m=0.5', '--workspace_bounds_type=0',
        f'--workspace_bounds_min_height_m={low}', f'--workspace_bounds_max_height_m={high}',
        '--mapping_type_dynamic', '--esdf_slice_min_height=0.3', '--esdf_slice_max_height=1.0',
        '--experimental_use_ground_plane_estimation', f'--ground_plane_output_path={run}/ground_plane.yaml',
    ]
    log = dest / 'nvblox.log'
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT')
    env.setdefault('ISAAC_ROS_WS', '/workspaces/isaac_ros-dev')
    with log.open('x') as stream:
        print(json.dumps(command), file=stream, flush=True)
        result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT, env=env)
    if result.returncode:
        raise ValueError(f'Nvblox が失敗しました。{log} を確認してください')
    pcd = dest / 'pointcloud_map.pcd'
    report = export_pointcloud(mesh, pcd)
    shutil.copyfile(metadata, dest / 'frames_meta.json')
    shutil.copyfile(run / 'poses/keyframe_pose_optimized.tum', dest / 'base_link.tum')
    return dict(report, frame='map', units='m', reconstruction='nvblox', depth_source='realsense',
                integration_distance_m=distance, source_mesh=mesh.name, pcd_sha256=digest(pcd),
                frames_meta_sha256=digest(metadata))


def generate(args):
    run = (RUNS / 'planar_vo' / args.run).resolve()
    summary = read_json(run / 'summary.json')
    if summary['schema'] != 'atd-planar-vo-v1' or summary['outcome'] != 'completed':
        raise ValueError('完了した planar_vo の比較結果を使用してください')
    bag = Path(summary['bag'])
    bag_hash = digest(bag / 'metadata.yaml')
    if summary['bag_metadata_sha256'] != bag_hash:
        raise ValueError('実行時の bag と metadata が一致しません')
    if not math.isfinite(args.distance_m) or args.distance_m <= 0:
        raise ValueError('統合距離は有限の正数で指定してください')
    dof = summary.get('dof', 3)
    tracks = {name: read_track(run / f'{name}.csv', summary['modes'][name], dof)
              for name in ('visual', 'gyro') if name in summary['modes']}
    if not tracks:
        raise ValueError('軌跡がありません')
    stamps, selection = select_stamps(tracks, args.keyframes_from, bag_hash)
    now = datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S')
    out = (args.output or RUNS / 'planar_vo_maps' / f'{now}_{uuid4().hex[:8]}').resolve()
    out.mkdir(parents=True, exist_ok=False)
    print(f'保存先 {out}', flush=True)
    with tempfile.TemporaryDirectory(prefix='.stage-', dir=out) as tmp:
        work = Path(tmp)
        selected, extrinsic, camera = stage(bag, stamps, work / 'images')
        report = dict(bag=str(bag), bag_metadata_sha256=bag_hash, run=str(run), dof=dof,
                      ground_constraint=summary.get('ground_constraint', False),
                      run_sha256=digest(run / 'summary.json'), keyframe_selection=selection,
                      selected_poses=len(stamps), matched_depth=len(selected), first_ns=selected[0],
                      last_ns=selected[-1], max_timestamp_offset_ns=0, modes={})
        print(f'同期した Depth {len(selected)}/{len(stamps)} 枚', flush=True)
        for name, track in tracks.items():
            print(f'[{name}] 統合開始', flush=True)
            dest = out / name
            info = fuse(work, dest, track, selected, extrinsic, camera, args.distance_m)
            info.update(trajectory_sha256=digest(run / f'{name}.csv'), mode=name, dof=dof,
                        ground_constraint=summary.get('ground_constraint', False))
            if name == 'gyro':
                for key in ('bias_rad_s', 'gyro_sigma_rad', 'max_gap_s'):
                    info[key] = summary[key]
                info.update(gyro_axes=summary.get('gyro_axes', 'z'), bias_x_rad_s=summary.get('bias_x_rad_s', 0.),
                            bias_y_rad_s=summary.get('bias_y_rad_s', 0.))
            save(dest / 'metadata.json', info)
            report['modes'][name] = info
            print(f'[{name}] {info["point_count"]:,} 点', flush=True)
    save(out / 'summary.json', report)


def main():
    parser = argparse.ArgumentParser(prog='atd replay planar-vo pointcloud', description=__doc__)
    parser.add_argument('--run', type=Path, required=True, help='planar_vo の実行 ID または絶対パス')
    parser.add_argument('--keyframes-from', type=Path, help='同じ bag の既存地図 ID。画像時刻だけを使用')
    parser.add_argument('--distance-m', type=float, default=4., help='Nvblox 統合距離 [m]')
    parser.add_argument('--output', type=Path, help='新規出力ディレクトリ')
    try:
        generate(parser.parse_args())
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        raise SystemExit(f'点群作成: {error}') from error


if __name__ == '__main__':
    main()
