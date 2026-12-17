"""NVIDIA 公式処理または ATD の Gyro Z で生成した地図を検査し、完成後に公開する。"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time

from .jobs import measure_stage
from .store import atomic_json, confined, identifier, read_json
from .transfers import inventory


TOPIC = re.compile(r'/[A-Za-z_][A-Za-z_0-9/]*$')
FRAME = re.compile(r'[A-Za-z_][A-Za-z_0-9/]*$')
ODOM_POSES = Path('nvidia/poses/odom_poses.tum')
OFFLINE_SLAM_MAX_MAP_SIZE = 0
DEFAULT_INPUTS = dict(left_image='/camera/camera/infra1/image_rect_raw', right_image='/camera/camera/infra2/image_rect_raw',
    left_info='/camera/camera/infra1/camera_info', right_info='/camera/camera/infra2/camera_info',
    base_frame='base_link', left_frame='camera_infra1_optical_frame', right_frame='camera_infra2_optical_frame')


def require_planar_map(source):
    options = source.get('mapping_options') if isinstance(source, dict) else None
    if not isinstance(options, dict) or options.get('ground_constraint') is not True:
        raise ValueError('平面拘束が有効と記録された地図が必要です。元の rosbag から新しい地図 ID で再生成してください')


def _ros_available():
    # The worker sources ROS even when the Web server started outside a ROS shell.
    return bool(shutil.which('ros2') or os.access('/opt/ros/lyrical/bin/ros2', os.X_OK))


def build_payload(store, body):
    key = identifier(body['id'])
    if (store.maps_root / key).exists():
        raise ValueError('同名の地図があります')
    bag = confined(store.record_root, body['bag'])
    if not (bag / 'metadata.yaml').is_file():
        raise ValueError('metadata.yaml のある bag を選択してください')
    inputs = dict(DEFAULT_INPUTS, **{k: body[k] for k in DEFAULT_INPUTS if k in body})
    for name, value in inputs.items():
        if not (TOPIC if name in ('left_image', 'right_image', 'left_info', 'right_info') else FRAME).fullmatch(value):
            raise ValueError('topic または frame が不正です: ' + name)
    if not _ros_available():
        raise ValueError('ROS 2 がありません。Notebook の ROS/CUDA コンテナ内で実行してください')
    payload = dict(id=key, bag=body['bag'], **inputs)
    if body.get('gyro_z') is not None:
        from . import gyro_mapping
        gyro_mapping.check(store, body['gyro_z'], inputs, DEFAULT_INPUTS)
        payload['gyro_z'] = body['gyro_z']
    return payload


def blank(key, title=None):
    return dict(schema='atd.hdmap.v1', id=key, title=title or key, revision=1, frame='map', closed=True,
                left=[], right=[], custom=[], lines={}, source={}, updated=time.time())


def stereo_topics(inputs):
    return dict(stereo_cameras=[dict(name='realsense', left=inputs['left_image'], right=inputs['right_image'],
        left_camera_info=inputs['left_info'], right_camera_info=inputs['right_info'],
        left_frame_id=inputs['left_frame'], right_frame_id=inputs['right_frame'])])


def map_build(store, task, payload, *, validate_source=None):
    direct = payload.get('extract_landmarks') is True
    payload = build_payload(store, payload)
    choice = payload.pop('gyro_z', None)
    key = payload['id']
    store.maps_root.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix='.build-', dir=store.maps_root))
    try:
        bag = confined(store.record_root, payload['bag'])
        config = stage / 'camera_topics.json'
        atomic_json(config, stereo_topics(payload))
        nvidia = stage / 'nvidia'
        nvidia.mkdir()
        gyro = None
        if choice is not None:
            from . import gyro_mapping
            command, gyro = gyro_mapping.create(store, task, payload, nvidia, choice)
        else:
            command = ['ros2', 'run', 'isaac_mapping_ros', 'create_map_offline.py', f'--sensor_data_bag={bag}',
                f'--base_output_folder={nvidia}', f'--camera_topic_config={config}', f"--base_link_name={payload['base_frame']}",
                '--use_raw_image=False', '--use_cusfm=False', '--use_cuvslam_opencv_compat=True',
                '--override', 'cuvslam.cfg_planar=true',
                '--override', f'cuvslam.cfg_slam_max_map_size={OFFLINE_SLAM_MAX_MAP_SIZE}',
                '--steps_to_run', 'edex', 'compute_poses']
            with measure_stage(task, 'NVIDIA の地図生成',
                               completed='NVIDIA の edex・compute_poses 完了（{seconds:.1f} 秒）。成果物を検査しています'):
                task.run(command, env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', ROS_DOMAIN_ID='93'))
        with measure_stage(task, '地図生成の成果物検査', completed='ATD の成果物検査完了（{seconds:.1f} 秒）'):
            candidates = sorted({p.resolve() for p in nvidia.rglob('cuvslam_map') if p.is_dir()})
            if len(candidates) != 1 or not candidates[0].is_relative_to(nvidia):
                raise ValueError('出力内の cuvslam_map 実体を一意に確認できません')
            if not any(p.stat().st_size for p in candidates[0].glob('*.mdb')):
                raise ValueError('非空の cuVSLAM .mdb 地図がありません')
            # NVIDIA の run 内部の名称を維持し、ATD が保持する map_dir を nvidia/ に揃える。
            run = candidates[0].parent
            if run != nvidia:
                holder = stage / '.nvidia-run'
                shutil.move(str(run), holder)
                shutil.rmtree(nvidia)
                os.rename(holder, nvidia)
            pose_path = ODOM_POSES.relative_to('nvidia').as_posix()
            files = inventory(nvidia, task.check, digest_paths={pose_path})
            task.check()
            document = blank(key)
            document['source'] = dict(kind='nvidia_offline', bag=payload['bag'], frame='map', pointcloud_status='pending',
                                     metadata_sha256=hashlib.sha256((bag / 'metadata.yaml').read_bytes()).hexdigest(), inputs=payload,
                                     mapping_options=dict(ground_constraint=True, slam_max_map_size=OFFLINE_SLAM_MAX_MAP_SIZE))
            if gyro:
                document['source']['mapping_options'].update(estimator='gyro_z', dof=6, gyro=gyro)
            # 標準 workflow の連続 VO は、指定した rig 基準の姿勢を ROS 軸で保存する。
            poses = files.get(pose_path)
            if poses and poses['size'] > 0:
                document['source']['odom_poses'] = dict(
                    path=ODOM_POSES.as_posix(), sha256=poses['sha256'], frame=payload['base_frame'])
            if validate_source:
                validate_source(document['source'])
            if direct:
                from .landmarks import prepare
                try:
                    prepare(stage, document, task)
                except (OSError, ValueError) as error:
                    # 再生が完了した地図は残し、抽出だけを後から再試行できるようにする。
                    task.log(f'特徴点を抽出できませんでした。地図を保存します。{error}')
                    document['source']['landmark_issue'] = str(error)
                else:
                    task.log(f"保存地図の特徴点 {document['source']['point_count']:,} 点を取得しました")
            atomic_json(stage / 'hdmap/map.json', document)
            atomic_json(stage / 'mapping.json', dict(command=command, source=document['source'], completed=time.time()))
            target = confined(store.maps_root, key, exists=False)
            if target.exists():
                raise ValueError('同名の地図が作成されています')
        task.check()
        os.rename(stage, target)
        return dict(map=key, cuvslam_ready=True, pointcloud_ready=document['source']['pointcloud_status'] == 'ready')
    except BaseException:
        # 失敗時もログは runs/web/jobs に残る。未公開の公式診断データも保持する。
        if stage.exists():
            failed = store.result_root / 'runs' / ('map-failed-' + task.key)
            if not failed.exists():
                shutil.move(str(stage), failed)
                task.log('未完成の診断データ: ' + str(failed))
        raise


def _vgl_bundle():
    repo = str(Path(__file__).resolve().parents[5])
    if repo not in sys.path:
        sys.path.insert(0, repo)
    from tools.vgl import bundle
    return bundle


def vgl_exports(store):
    items = []
    for path, manifest, error in _vgl_bundle().list_exports(store.result_root):
        if error is None:
            items.append(dict(asset_id=manifest['asset_id'], export_id=manifest['export_id'],
                              width=manifest['model']['width'], height=manifest['model']['height'],
                              model_dir=path.relative_to(store.result_root).as_posix()))
    return dict(items=items, result_root=str(store.result_root))


def vgl_payload(store, key, body):
    identifier(key)
    folder = confined(store.maps_root, key)
    models = confined(store.result_root, body['model_dir'])
    frames = folder / 'nvidia/map_frames/rectified'
    if not (frames / 'frames_meta.json').is_file():
        raise ValueError('保存画像 map_frames/rectified/frames_meta.json がありません')
    from atd_processing.vgl_transaction import check_preparable
    check_preparable(folder)
    if not _ros_available():
        raise ValueError('ROS 2 / GPU のある Notebook 環境で実行してください')
    _vgl_bundle().validate_bundle(models)
    return dict(id=key, model_dir=body['model_dir'])


def vgl_build(store, task, payload):
    payload = vgl_payload(store, payload['id'], payload)
    repo = Path(__file__).resolve().parents[5]
    helper = repo / 'apps/web/processing/atd_processing/vgl_prepare.py'
    try:
        task.run(['/usr/bin/python3', str(helper), str(store.result_root), payload['id'], payload['model_dir']], ros=True)
    except BaseException:
        # 取消で helper が途中終了しても、自ジョブの未完了公開を戻して再試行可能にする。
        from atd_processing.vgl_transaction import recover
        recover(store.folder(payload['id']))
        raise
    profile = read_json(store.folder(payload['id']) / 'vgl.json')
    if profile.get('status') != 'complete':
        raise ValueError('完成した VGL 地図を確認できません')
    return dict(map=payload['id'], vgl_ready=True, runtime_model_dir=profile['runtime_model_dir'])
