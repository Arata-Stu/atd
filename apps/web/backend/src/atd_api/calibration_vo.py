"""Generate and publish continuous VO for calibration without publishing a map."""
import hashlib
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from . import offline
from .store import atomic_json, confined, identifier, read_json
from .transfers import inventory


POSE_RUNS = Path('runs/vehicle_calibration_vo')
UNSUPPORTED_SDK = 4


def _record_generation_timings(task, output, elapsed):
    record = getattr(task, 'record_timing', None)
    if not callable(record):
        return
    try:
        timings = read_json(confined(output, 'timings.json'))
    except (OSError, ValueError):
        timings = None
    if not isinstance(timings, list) or not timings or any(
            not isinstance(row, dict) or not isinstance(row.get('label'), str) or not row['label'].strip()
            or type(row.get('seconds')) not in (float, int) or not 0 <= row['seconds'] < float('inf')
            for row in timings):
        record('校正用 VO の生成', elapsed)
        return
    for row in timings:
        record(row['label'], row['seconds'])


def build(store, task, pose_id, bag, bag_digest):
    root = confined(store.result_root, POSE_RUNS, exists=False)
    target = confined(root, identifier(pose_id), exists=False)
    if target.exists():
        raise ValueError('同名の車両校正用 VO があります')
    bag_path = confined(store.record_root, bag)
    metadata = confined(bag_path, 'metadata.yaml')
    if hashlib.sha256(metadata.read_bytes()).hexdigest() != bag_digest:
        raise ValueError('要求後に bag の metadata が変わりました。選び直してください')
    inputs = offline.DEFAULT_INPUTS.copy()
    map_size = offline.OFFLINE_SLAM_MAX_MAP_SIZE
    root.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.vo-', dir=root) as directory:
        stage = Path(directory)
        config = stage / 'camera_topics.json'
        atomic_json(config, offline.stereo_topics(inputs))
        nvidia = stage / 'nvidia'
        nvidia.mkdir()
        command = ['ros2', 'run', 'atd_vehicle_calibration', 'generate_vo', '--bag', str(bag_path),
                   '--output', str(nvidia), '--camera-config', str(config), '--base-frame', inputs['base_frame'],
                   '--slam-max-map-size', str(map_size)]
        started = time.monotonic()
        try:
            status = task.run(command, allowed_exit_codes=(0, UNSUPPORTED_SDK),
                              env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', ROS_DOMAIN_ID='93'))
        finally:
            _record_generation_timings(task, nvidia, time.monotonic() - started)
        if status == UNSUPPORTED_SDK:
            task.log('導入済みの NVIDIA SDK は校正用 VO の短縮経路に対応していません。公式地図生成を使います')
            return False
        pose_path = offline.ODOM_POSES.relative_to('nvidia').as_posix()
        poses = inventory(nvidia, task.check, digest_paths={pose_path}).get(pose_path)
        if not poses or poses['size'] <= 0:
            raise ValueError('校正用の非空の odom_poses.tum が生成されませんでした')
        if hashlib.sha256(metadata.read_bytes()).hexdigest() != bag_digest:
            raise ValueError('VO 生成中に bag の metadata が変わりました。選び直してください')
        source = dict(kind='nvidia_calibration_vo', bag=bag, metadata_sha256=bag_digest, inputs=inputs,
                      mapping_options=dict(ground_constraint=True, slam_max_map_size=map_size),
                      odom_poses=dict(path=offline.ODOM_POSES.as_posix(), sha256=poses['sha256'],
                                      frame=inputs['base_frame']))
        atomic_json(stage / 'mapping.json', dict(command=command, source=source, completed=time.time()))
        task.log(f'校正用の連続 VO を生成しました（{time.monotonic() - started:.1f} 秒）')
        task.check()
        if target.exists():
            raise ValueError('同名の車両校正用 VO があります')
        stage.rename(target)
    return True
