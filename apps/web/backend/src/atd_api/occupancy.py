"""Run the NVIDIA depth and reconstruction stages on a saved map copy."""
from contextlib import contextmanager
import math
import os
from pathlib import Path
import shutil
import tempfile
from typing import Literal, get_args

from .capture import _copy_tree, digest
from .jobs import measure_stage
from .store import atomic_json, confined, read_json


IMAGE = 'occupancy_map_before_adjustment.png'
YAML = 'occupancy_map_before_adjustment.yaml'
FRAMES = 'map_frames/rectified/frames_meta.json'
DIRECTORY = 'occupancy'
DENSE_DIRECTORY = 'dense_pointcloud'
DENSE_RANGES_DIRECTORY = 'dense_pointcloud_ranges'
DENSE_REALSENSE_DIRECTORY = 'dense_pointcloud_realsense'
DepthSource = Literal['foundationstereo', 'realsense']
DEFAULT_DEPTH_SOURCE = 'foundationstereo'
DepthSelection = Literal['cuvslam', 'motion_10cm_5deg', 'motion_5cm_2deg', 'all']
DEFAULT_DEPTH_SELECTION = 'cuvslam'
TRAJECTORY = 'poses/keyframe_pose_optimized.tum'
DEFAULT_INTEGRATION_DISTANCE_M = 4.
PCD = 'pointcloud_map.pcd'
MAP_MESH = 'mesh_before_adjustment.ply'
RECONSTRUCTION = 'reconstruction.json'
DOMAIN = 93
MODEL_SETUP = 'ros2 run isaac_ros_foundationstereo_models_install install_foundationstereo_models.sh --eula --model_res low_res'


def assets(folder):
    output = confined(folder, DIRECTORY, exists=False)
    if not output.exists():
        return None
    info = read_json(confined(output, 'overlay.json'))
    image = confined(output, IMAGE)
    if not image.is_file() or not image.stat().st_size or info.get('frame') != 'map':
        raise ValueError('保存済み Occupancy Grid の画像・座標情報を確認できません')
    return info, image


def status(store, key):
    folder, doc = store.folder(key), store.load_map(key)
    try:
        saved = assets(folder)
        if saved:
            return dict(ready=False, overlay=saved[0])
        require_reconstruction_inputs(folder, doc)
        return dict(ready=True, overlay=None)
    except (ValueError, OSError) as error:
        return dict(ready=False, overlay=None, issue=str(error))


def integration_distance(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError('Nvblox の統合距離は有限の正数 [m] を指定してください')
    return float(value)


def payload(store, key, revision, distance=DEFAULT_INTEGRATION_DISTANCE_M):
    distance = integration_distance(distance)
    if store.load_map(key)['revision'] != revision:
        raise ValueError('地図が更新されました。再読み込みしてください')
    available = status(store, key)
    if not available['ready']:
        raise ValueError(available.get('issue') or 'Occupancy Grid は作成済みです')
    return dict(id=key, revision=revision, integration_distance_m=distance)


def require_reconstruction_inputs(folder, doc, depth_source=DEFAULT_DEPTH_SOURCE):
    if doc.get('source', {}).get('kind') != 'nvidia_offline' or doc.get('frame') != 'map':
        raise ValueError('rosbag から作成した NVIDIA 地図を選択してください')
    frames = confined(folder, 'nvidia/' + FRAMES, exists=False)
    if (not frames.is_file()
            or not any(p.is_file() and p.suffix.lower() in ('.png', '.jpg', '.jpeg') for p in frames.parent.rglob('*'))):
        raise ValueError('cuVSLAM 地図作成時の保存画像と姿勢が必要です')
    if not (shutil.which('ros2') or os.access('/opt/ros/lyrical/bin/ros2', os.X_OK)):
        raise ValueError('Notebook の ROS / CUDA コンテナで実行してください')
    if depth_source == 'realsense':
        return
    workspace = os.environ.get('ISAAC_ROS_WS')
    engine = Path(workspace or '/') / 'isaac_ros_assets/models/foundationstereo/deployable_v2.0/foundationstereo_320x736.engine'
    if not workspace or not engine.is_file() or not engine.stat().st_size:
        raise ValueError('FoundationStereo を準備してください。' + MODEL_SETUP)


def realsense_inputs(store, doc):
    import yaml
    from atd_processing.realsense_map_depth import REQUIRED_TOPICS

    source = doc.get('source', {})
    bag_name = source.get('bag')
    left_frame = source.get('inputs', {}).get('left_frame')
    if not bag_name or not left_frame or not source.get('metadata_sha256'):
        raise ValueError('地図作成時の元 bag、metadata hash、左カメラ frame の記録が必要です')
    bag = confined(store.record_root, bag_name)
    metadata = confined(bag, 'metadata.yaml')
    if digest(metadata) != source['metadata_sha256']:
        raise ValueError('地図作成時と元 bag の metadata hash が一致しません')
    try:
        info = yaml.safe_load(metadata.read_text(encoding='utf-8'))['rosbag2_bagfile_information']
        storage = info['storage_identifier']
        topics = {item['topic_metadata']['name']: item['topic_metadata']['type']
                  for item in info['topics_with_message_count'] if item['message_count'] > 0}
    except (yaml.YAMLError, TypeError, KeyError) as error:
        raise ValueError('元 bag の metadata.yaml に記録形式またはトピック情報がありません') from error
    missing = [name for name, kind in REQUIRED_TOPICS.items() if topics.get(name) != kind]
    if missing:
        raise ValueError(f'元 bag に D455 地図作成に必要な記録がありません: {", ".join(missing)}')
    if not isinstance(storage, str) or not storage:
        raise ValueError('元 bag の記録形式が不正です')
    return bag, left_frame, storage


def dense_directory(distance, depth_source=DEFAULT_DEPTH_SOURCE, depth_selection=DEFAULT_DEPTH_SELECTION):
    if depth_selection not in get_args(DepthSelection):
        raise ValueError('未対応の NDT 地図用 Depth 選択方式です')
    if depth_source == 'realsense':
        # Preserve existing paths and the one-level NDT replay discovery pattern.
        suffix = '' if depth_selection == DEFAULT_DEPTH_SELECTION else '-' + depth_selection
        return f'{DENSE_REALSENSE_DIRECTORY}/{str(distance).removesuffix(".0")}m{suffix}'
    if depth_selection != DEFAULT_DEPTH_SELECTION:
        raise ValueError('独立した Depth 選択は RealSense D455 で使用できます')
    if depth_source != DEFAULT_DEPTH_SOURCE:
        raise ValueError('未対応の NDT 地図深度ソースです')
    if distance == DEFAULT_INTEGRATION_DISTANCE_M:
        return DENSE_DIRECTORY
    return f'{DENSE_RANGES_DIRECTORY}/{str(distance).removesuffix(".0")}m'


def dense_assets(folder, distance=DEFAULT_INTEGRATION_DISTANCE_M, depth_source=DEFAULT_DEPTH_SOURCE,
                 depth_selection=DEFAULT_DEPTH_SELECTION):
    output = confined(folder, dense_directory(integration_distance(distance), depth_source, depth_selection), exists=False)
    if not output.exists():
        return None
    path = confined(output, PCD)
    metadata = read_json(confined(output, 'metadata.json'))
    if (not path.is_file() or not path.stat().st_size or not isinstance(metadata, dict)
            or metadata.get('frame') != 'map' or type(metadata.get('point_count')) is not int
            or metadata['point_count'] < 1 or metadata.get('depth_source', DEFAULT_DEPTH_SOURCE) != depth_source
            or metadata.get('depth_selection', DEFAULT_DEPTH_SELECTION) != depth_selection):
        raise ValueError('保存済みの3D点群地図を確認できません')
    return metadata, path


def reusable_occupancy_mesh(folder, distance, frames_digest=None):
    try:
        mesh = confined(folder, f'{DIRECTORY}/{MAP_MESH}', exists=False)
        if not mesh.is_file() or not mesh.stat().st_size:
            return None
        info = read_json(confined(folder, f'{DIRECTORY}/{RECONSTRUCTION}'))
        if (not isinstance(info, dict) or info.get('frame') != 'map' or not info.get('mesh_sha256') or
                integration_distance(info.get('integration_distance_m')) != distance):
            return None
        if frames_digest is None:
            frames_digest = digest(confined(folder, 'nvidia/' + FRAMES))
        if info.get('frames_meta_sha256') == frames_digest:
            return mesh, info['mesh_sha256']
    except (ValueError, OSError):
        return None
    return None


def dense_distances(folder, depth_source=DEFAULT_DEPTH_SOURCE, depth_selection=DEFAULT_DEPTH_SELECTION):
    ranges = []
    if depth_source == DEFAULT_DEPTH_SOURCE and confined(folder, DENSE_DIRECTORY, exists=False).is_dir():
        ranges.append(DEFAULT_INTEGRATION_DISTANCE_M)
    ranges_directory = DENSE_REALSENSE_DIRECTORY if depth_source == 'realsense' else DENSE_RANGES_DIRECTORY
    directory = confined(folder, ranges_directory, exists=False)
    if directory.is_dir():
        for item in directory.iterdir():
            try:
                distance = integration_distance(float(item.name.split('m', 1)[0]))
                if (item.name == Path(dense_directory(distance, depth_source, depth_selection)).name
                        and dense_assets(folder, distance, depth_source, depth_selection)):
                    ranges.append(distance)
            except (ValueError, OSError):
                continue
    return sorted(set(ranges))


def dense_status(store, key, distance=DEFAULT_INTEGRATION_DISTANCE_M, depth_source=DEFAULT_DEPTH_SOURCE,
                 depth_selection=DEFAULT_DEPTH_SELECTION):
    distance = integration_distance(distance)
    folder, doc = store.folder(key), store.load_map(key)
    options = dict(available_distances_m=[])
    try:
        options = dict(available_distances_m=dense_distances(folder, depth_source, depth_selection))
        saved = dense_assets(folder, distance, depth_source, depth_selection)
        if saved:
            return dict(ready=False, cloud=saved[0], **options)
        if (depth_source == DEFAULT_DEPTH_SOURCE and
                doc.get('source', {}).get('kind') == 'nvidia_offline' and doc.get('frame') == 'map'
                and reusable_occupancy_mesh(folder, distance)):
            return dict(ready=True, cloud=None, reuse_occupancy_mesh=True, **options)
        if depth_source == 'realsense':
            require_reconstruction_inputs(folder, doc, depth_source)
            realsense_inputs(store, doc)
            if depth_selection != DEFAULT_DEPTH_SELECTION:
                poses = confined(folder, 'nvidia/' + TRAJECTORY, exists=False)
                if not poses.is_file() or not poses.stat().st_size:
                    raise ValueError('独立した Depth 選択には最適化済み軌跡 keyframe_pose_optimized.tum が必要です')
        else:
            require_reconstruction_inputs(folder, doc)
        return dict(ready=True, cloud=None, **options)
    except (ValueError, OSError) as error:
        return dict(ready=False, cloud=None, issue=str(error), **options)


def dense_payload(store, key, revision, distance=DEFAULT_INTEGRATION_DISTANCE_M, depth_source=DEFAULT_DEPTH_SOURCE,
                  depth_selection=DEFAULT_DEPTH_SELECTION):
    distance = integration_distance(distance)
    if store.load_map(key)['revision'] != revision:
        raise ValueError('地図が更新されました。再読み込みしてください')
    available = dense_status(store, key, distance, depth_source, depth_selection)
    if not available['ready']:
        raise ValueError(available.get('issue') or '3D 点群地図は作成済みです')
    payload = dict(id=key, revision=revision, integration_distance_m=distance)
    if depth_source != DEFAULT_DEPTH_SOURCE:
        payload['depth_source'] = depth_source
        payload['depth_selection'] = depth_selection
    return payload


def relocate(value, run):
    if isinstance(value, dict):
        return {key: relocate(item, run) for key, item in value.items()}
    if isinstance(value, list):
        return [relocate(item, run) for item in value]
    if isinstance(value, str) and value.startswith('/') and '/map_frames/' in value:
        relative = value.rsplit('/map_frames/', 1)[1]
        return str(confined(run, 'map_frames/' + relative))
    return value


@contextmanager
def reconstruction_output(store, task, request, directory, label):
    key, revision = request['id'], request['revision']
    folder = store.folder(key)
    source = confined(folder, 'nvidia')
    frames_digest = digest(confined(source, FRAMES))
    with tempfile.TemporaryDirectory(prefix=f'.{Path(directory).parts[0]}-', dir=store.maps_root) as temp:
        work = Path(temp)
        ready = work / 'publish'
        ready.mkdir()
        yield source, work / 'nvidia', ready, frames_digest
        with store.lock('maps'):
            task.check()
            if store.load_map(key)['revision'] != revision or digest(confined(source, FRAMES)) != frames_digest:
                raise ValueError('生成中に地図または保存画像・姿勢が変更されました')
            target = confined(folder, directory, exists=False)
            if target.exists():
                raise ValueError(f'{label} は作成済みです')
            target.parent.mkdir(parents=True, exist_ok=True)
            ready.rename(target)


def run_reconstruction(task, source, run, distance):
    task.check()
    task.log('既存の画像・姿勢を保護する作業コピーを作成しています')
    with measure_stage(task, '画像・姿勢の作業コピー', completed='作業コピーの準備に {seconds:.2f} 秒かかりました'):
        rectified = Path(FRAMES).parent
        (run / rectified).parent.mkdir(parents=True)
        _copy_tree(confined(source, rectified), run / rectified, task.check)
        # NVIDIA の occupancy は最適化済みキーフレーム姿勢から統合範囲を調整する。
        poses = confined(source, 'poses', exists=False)
        if poses.exists():
            _copy_tree(poses, run / 'poses', task.check)
        for meta in (run / rectified).rglob('frames_meta.json'):
            task.check()
            atomic_json(meta, relocate(read_json(meta), run))
    with measure_stage(task, 'FoundationStereo 深度推定・Nvblox 統合',
                       completed='FoundationStereo 深度推定と Nvblox 統合に {seconds:.2f} 秒かかりました'):
        _run_nvblox(task, run, distance, ('depth', 'occupancy'),
                    ('--depth_model=foundationstereo', '--fs_model_res=low_res'))


def _run_nvblox(task, run, distance, steps, depth_args=()):
    task.log(f'Nvblox 統合距離 {distance:g} m')
    task.run(['ros2', 'run', 'isaac_mapping_ros', 'create_map_offline.py', f'--map_dir={run}',
              *depth_args, '--print_mode=all',
              '--override', 'nvblox.fit_to_z0=false',
              '--override', f'nvblox.projective_integrator_max_integration_distance_m={distance}',
              '--steps_to_run', *steps],
             env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', ROS_DOMAIN_ID=str(DOMAIN)))


def run_realsense_reconstruction(store, task, source, run, doc, distance, depth_selection):
    bag, left_frame, storage = realsense_inputs(store, doc)
    helper = Path(__file__).resolve().parents[3] / 'processing/atd_processing/realsense_map_depth.py'
    poses = confined(source, 'poses', exists=False)
    if poses.exists():
        run.mkdir()
        _copy_tree(poses, run / 'poses', task.check)
    with measure_stage(task, '記録済み D455 Depth と地図の姿勢を対応付け'):
        args = ['/usr/bin/python3', str(helper), str(bag), str(confined(source, FRAMES)),
                str(run), left_frame, storage]
        if depth_selection != DEFAULT_DEPTH_SELECTION:
            args.append(depth_selection)
        task.run(args, ros=True)
    with measure_stage(task, '記録済み D455 Depth を Nvblox で統合'):
        _run_nvblox(task, run, distance, ('occupancy',))
    realsense_inputs(store, doc)
    return read_json(confined(run, 'realsense_depth.json'))


def generate(store, task, request):
    parameters = payload(store, request['id'], request['revision'],
                         request.get('integration_distance_m', DEFAULT_INTEGRATION_DISTANCE_M))
    distance = parameters['integration_distance_m']
    with reconstruction_output(store, task, request, DIRECTORY, 'Occupancy Grid') as (source, run, ready, frames_digest):
        run_reconstruction(task, source, run, distance)
        with measure_stage(task, 'Occupancy Grid の座標検査・保存準備'):
            helper = Path(__file__).resolve().parents[3] / 'processing/atd_processing/occupancy_metadata.py'
            task.run(['/usr/bin/python3', str(helper), str(run), str(ready)])
            overlay = ready / 'overlay.json'
            atomic_json(overlay, dict(read_json(overlay), integration_distance_m=distance))
            shutil.move(confined(run, IMAGE), ready / IMAGE)
            mesh = confined(run, MAP_MESH, exists=False)
            if mesh.is_file() and mesh.stat().st_size:
                task.check()
                atomic_json(ready / RECONSTRUCTION, dict(frame='map', frames_meta_sha256=frames_digest,
                                                        mesh_sha256=digest(mesh), integration_distance_m=distance))
                mesh.rename(ready / MAP_MESH)
    return dict(map=request['id'], occupancy_ready=True)


def generate_dense(store, task, request):
    from atd_processing.dense_pointcloud import export_pointcloud

    key = request['id']
    parameters = dense_payload(store, key, request['revision'],
                               request.get('integration_distance_m', DEFAULT_INTEGRATION_DISTANCE_M),
                               request.get('depth_source', DEFAULT_DEPTH_SOURCE),
                               request.get('depth_selection', DEFAULT_DEPTH_SELECTION))
    distance = parameters['integration_distance_m']
    depth_source = parameters.get('depth_source', DEFAULT_DEPTH_SOURCE)
    depth_selection = parameters.get('depth_selection', DEFAULT_DEPTH_SELECTION)
    with reconstruction_output(store, task, request, dense_directory(distance, depth_source, depth_selection),
                               '3D 点群地図') as (source, run, ready, frames_digest):
        saved = reusable_occupancy_mesh(source.parent, distance, frames_digest) if depth_source == DEFAULT_DEPTH_SOURCE else None
        provenance = {}
        if saved and digest(saved[0]) == saved[1]:
            mesh = saved[0]
            task.log(f'Occupancy Grid 作成時の地面合わせ前メッシュを再利用します（{distance:g} m）')
        else:
            doc = store.load_map(key)
            if depth_source == 'realsense':
                association = run_realsense_reconstruction(store, task, source, run, doc, distance, depth_selection)
                provenance.update(bag_metadata_sha256=doc['source']['metadata_sha256'],
                                  depth_association=association, depth_selection=depth_selection)
                if depth_selection != DEFAULT_DEPTH_SELECTION:
                    trajectory_digest = digest(confined(run, TRAJECTORY))
                    if (digest(confined(source, TRAJECTORY)) != trajectory_digest
                            or association.get('selection') != depth_selection):
                        raise ValueError('最適化済み姿勢または Depth の選択方式が一致しません')
                    provenance['trajectory_sha256'] = trajectory_digest
            else:
                require_reconstruction_inputs(source.parent, doc)
                task.log(f'統合距離 {distance:g} m で再利用できるメッシュがないため、3Dメッシュを再構築します')
                run_reconstruction(task, source, run, distance)
            mesh = confined(run, MAP_MESH, exists=False)
            if not mesh.is_file():
                raise ValueError('Nvblox の地面合わせ前メッシュがありません。地図作成ログを確認してください')
        task.check()
        task.log('地面合わせ前のメッシュから map 座標の XYZ PCD を作成しています')
        with measure_stage(task, 'メッシュから NDT 用点群に変換'):
            metadata = export_pointcloud(mesh, ready / PCD)
            atomic_json(ready / 'metadata.json', dict(
                metadata, frame='map', units='m', depth_source=depth_source, reconstruction='nvblox',
                source_mesh=MAP_MESH, frames_meta_sha256=frames_digest, integration_distance_m=distance, **provenance))
    return dict(map=key, point_count=metadata['point_count'])
