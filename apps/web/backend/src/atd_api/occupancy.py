"""Run the NVIDIA depth and reconstruction stages on a saved map copy."""
from contextlib import contextmanager
import math
import os
from pathlib import Path
import shutil
import tempfile

from .capture import _copy_tree, digest
from .jobs import measure_stage
from .store import atomic_json, confined, read_json


IMAGE = 'occupancy_map_before_adjustment.png'
YAML = 'occupancy_map_before_adjustment.yaml'
FRAMES = 'map_frames/rectified/frames_meta.json'
DIRECTORY = 'occupancy'
DENSE_DIRECTORY = 'dense_pointcloud'
DENSE_RANGES_DIRECTORY = 'dense_pointcloud_ranges'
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


def require_reconstruction_inputs(folder, doc):
    if doc.get('source', {}).get('kind') != 'nvidia_offline' or doc.get('frame') != 'map':
        raise ValueError('rosbag から作成した NVIDIA 地図を選択してください')
    frames = confined(folder, 'nvidia/' + FRAMES, exists=False)
    if (not frames.is_file()
            or not any(p.is_file() and p.suffix.lower() in ('.png', '.jpg', '.jpeg') for p in frames.parent.rglob('*'))):
        raise ValueError('cuVSLAM 地図作成時の保存画像と姿勢が必要です')
    if not (shutil.which('ros2') or os.access('/opt/ros/lyrical/bin/ros2', os.X_OK)):
        raise ValueError('Notebook の ROS / CUDA コンテナで実行してください')
    workspace = os.environ.get('ISAAC_ROS_WS')
    engine = Path(workspace or '/') / 'isaac_ros_assets/models/foundationstereo/deployable_v2.0/foundationstereo_320x736.engine'
    if not workspace or not engine.is_file() or not engine.stat().st_size:
        raise ValueError('FoundationStereo を準備してください。' + MODEL_SETUP)


def dense_directory(distance):
    if distance == DEFAULT_INTEGRATION_DISTANCE_M:
        return DENSE_DIRECTORY
    return f'{DENSE_RANGES_DIRECTORY}/{str(distance).removesuffix(".0")}m'


def dense_assets(folder, distance=DEFAULT_INTEGRATION_DISTANCE_M):
    output = confined(folder, dense_directory(integration_distance(distance)), exists=False)
    if not output.exists():
        return None
    path = confined(output, PCD)
    metadata = read_json(confined(output, 'metadata.json'))
    if (not path.is_file() or not path.stat().st_size or not isinstance(metadata, dict)
            or metadata.get('frame') != 'map' or type(metadata.get('point_count')) is not int
            or metadata['point_count'] < 1):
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


def dense_distances(folder):
    ranges = [DEFAULT_INTEGRATION_DISTANCE_M] if confined(folder, DENSE_DIRECTORY, exists=False).is_dir() else []
    directory = confined(folder, DENSE_RANGES_DIRECTORY, exists=False)
    if directory.is_dir():
        for item in directory.iterdir():
            try:
                distance = integration_distance(float(item.name.removesuffix('m')))
                if item.name == Path(dense_directory(distance)).name and dense_assets(folder, distance):
                    ranges.append(distance)
            except (ValueError, OSError):
                continue
    return sorted(set(ranges))


def dense_status(store, key, distance=DEFAULT_INTEGRATION_DISTANCE_M):
    distance = integration_distance(distance)
    folder, doc = store.folder(key), store.load_map(key)
    options = dict(available_distances_m=[])
    try:
        options = dict(available_distances_m=dense_distances(folder))
        saved = dense_assets(folder, distance)
        if saved:
            return dict(ready=False, cloud=saved[0], **options)
        if (doc.get('source', {}).get('kind') == 'nvidia_offline' and doc.get('frame') == 'map'
                and reusable_occupancy_mesh(folder, distance)):
            return dict(ready=True, cloud=None, reuse_occupancy_mesh=True, **options)
        require_reconstruction_inputs(folder, doc)
        return dict(ready=True, cloud=None, **options)
    except (ValueError, OSError) as error:
        return dict(ready=False, cloud=None, issue=str(error), **options)


def dense_payload(store, key, revision, distance=DEFAULT_INTEGRATION_DISTANCE_M):
    distance = integration_distance(distance)
    if store.load_map(key)['revision'] != revision:
        raise ValueError('地図が更新されました。再読み込みしてください')
    available = dense_status(store, key, distance)
    if not available['ready']:
        raise ValueError(available.get('issue') or '3D 点群地図は作成済みです')
    return dict(id=key, revision=revision, integration_distance_m=distance)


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
        task.log(f'Nvblox 統合距離 {distance:g} m')
        task.run(['ros2', 'run', 'isaac_mapping_ros', 'create_map_offline.py', f'--map_dir={run}',
                  '--depth_model=foundationstereo', '--fs_model_res=low_res', '--print_mode=all',
                  '--override', 'nvblox.fit_to_z0=false',
                  '--override', f'nvblox.projective_integrator_max_integration_distance_m={distance}',
                  '--steps_to_run', 'depth', 'occupancy'],
                 env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', ROS_DOMAIN_ID=str(DOMAIN)))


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
                               request.get('integration_distance_m', DEFAULT_INTEGRATION_DISTANCE_M))
    distance = parameters['integration_distance_m']
    with reconstruction_output(store, task, request, dense_directory(distance), '3D 点群地図') as (source, run, ready, frames_digest):
        saved = reusable_occupancy_mesh(source.parent, distance, frames_digest)
        if saved and digest(saved[0]) == saved[1]:
            mesh = saved[0]
            task.log(f'Occupancy Grid 作成時の地面合わせ前メッシュを再利用します（{distance:g} m）')
        else:
            require_reconstruction_inputs(source.parent, store.load_map(key))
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
                metadata, frame='map', units='m', depth_source='foundationstereo', reconstruction='nvblox',
                source_mesh=MAP_MESH, frames_meta_sha256=frames_digest, integration_distance_m=distance))
    return dict(map=key, point_count=metadata['point_count'])
