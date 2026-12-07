"""Run optional NVIDIA stereo depth and occupancy stages on a saved map copy."""
import os
from pathlib import Path
import shutil
import tempfile

from .capture import _copy_tree, digest
from .store import atomic_json, confined, read_json


IMAGE = 'occupancy_map_before_adjustment.png'
YAML = 'occupancy_map_before_adjustment.yaml'
FRAMES = 'map_frames/rectified/frames_meta.json'
DIRECTORY = 'occupancy'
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
        if doc.get('source', {}).get('kind') != 'nvidia_offline' or doc.get('frame') != 'map':
            raise ValueError('rosbag から作成した NVIDIA 地図を選択してください')
        rectified = confined(folder, 'nvidia/map_frames/rectified', exists=False)
        if (not confined(folder, 'nvidia/' + FRAMES, exists=False).is_file()
                or not any(p.is_file() and p.suffix.lower() in ('.png', '.jpg', '.jpeg') for p in rectified.rglob('*'))):
            raise ValueError('cuVSLAM 地図作成時の保存画像と姿勢が必要です')
        if not (shutil.which('ros2') or os.access('/opt/ros/lyrical/bin/ros2', os.X_OK)):
            raise ValueError('Notebook の ROS / CUDA コンテナで実行してください')
        workspace = os.environ.get('ISAAC_ROS_WS')
        engine = Path(workspace or '/') / 'isaac_ros_assets/models/foundationstereo/deployable_v2.0/foundationstereo_320x736.engine'
        if not workspace or not engine.is_file() or not engine.stat().st_size:
            raise ValueError('FoundationStereo を準備してください。' + MODEL_SETUP)
        return dict(ready=True, overlay=None)
    except (ValueError, OSError) as error:
        return dict(ready=False, overlay=None, issue=str(error))


def payload(store, key, revision):
    if store.load_map(key)['revision'] != revision:
        raise ValueError('地図が更新されました。再読み込みしてください')
    available = status(store, key)
    if not available['ready']:
        raise ValueError(available.get('issue') or 'Occupancy Grid は作成済みです')
    return dict(id=key, revision=revision)


def relocate(value, run):
    if isinstance(value, dict):
        return {key: relocate(item, run) for key, item in value.items()}
    if isinstance(value, list):
        return [relocate(item, run) for item in value]
    if isinstance(value, str) and value.startswith('/') and '/map_frames/' in value:
        relative = value.rsplit('/map_frames/', 1)[1]
        return str(confined(run, 'map_frames/' + relative))
    return value


def generate(store, task, request):
    key, revision = request['id'], request['revision']
    payload(store, key, revision)
    folder = store.folder(key)
    source = confined(folder, 'nvidia')
    frames_digest = digest(confined(source, FRAMES))
    with tempfile.TemporaryDirectory(prefix='.occupancy-', dir=store.maps_root) as temp:
        work = Path(temp)
        run = work / 'nvidia'
        task.log('既存の画像・姿勢を保護する作業コピーを作成しています')
        _copy_tree(source, run, task.check)
        for meta in (run / 'map_frames').rglob('frames_meta.json'):
            task.check()
            atomic_json(meta, relocate(read_json(meta), run))
        shutil.rmtree(run / 'map_frames/depth', ignore_errors=True)
        for name in (IMAGE, YAML, 'occupancy_map.png', 'occupancy_map.yaml', 'ground_plane.yaml',
                     'mesh.ply', 'mesh_before_adjustment.ply', 'T_world_to_z0.json'):
            (run / name).unlink(missing_ok=True)
        task.run(['ros2', 'run', 'isaac_mapping_ros', 'create_map_offline.py', f'--map_dir={run}',
                  '--depth_model=foundationstereo', '--fs_model_res=low_res', '--print_mode=all',
                  '--steps_to_run', 'depth', 'occupancy'],
                 env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', ROS_DOMAIN_ID=str(DOMAIN)))
        ready = work / 'publish'
        ready.mkdir()
        helper = Path(__file__).resolve().parents[3] / 'processing/atd_processing/occupancy_metadata.py'
        task.run(['/usr/bin/python3', str(helper), str(run), str(ready)])
        shutil.move(confined(run, IMAGE), ready / IMAGE)
        with store.lock('maps'):
            task.check()
            if store.load_map(key)['revision'] != revision or digest(confined(source, FRAMES)) != frames_digest:
                raise ValueError('生成中に地図または保存画像・姿勢が変更されました')
            target = confined(folder, DIRECTORY, exists=False)
            if target.exists():
                raise ValueError('Occupancy Grid は作成済みです')
            ready.rename(target)
    return dict(map=key, occupancy_ready=True)
