"""保存済みの cuVSLAM 特徴点を HDMap の編集背景として公開する。"""
import os
from pathlib import Path
import shutil
import tempfile
import time
import uuid

from atd_processing.landmark_map import extract_landmarks
from .offline import require_planar_map
from .store import atomic_json, confined

EXTRACTOR = Path(os.environ.get('ATD_PLANAR_VO_DIR', Path(__file__).resolve().parents[5] / '.cache/planar_vo/build')) / 'bin/map_extractor'


def inputs(folder, document):
    source = document.get('source') or {}
    if source.get('kind') != 'nvidia_offline' or document.get('frame') != 'map':
        raise ValueError('rosbag から作成した cuVSLAM 地図を選択してください')
    if source.get('pointcloud_status') != 'pending' or source.get('capture_relative'):
        raise ValueError('取得済みの点群は置き換えません')
    require_planar_map(source)
    if not EXTRACTOR.is_file() or not os.access(EXTRACTOR, os.X_OK):
        raise ValueError('特徴点抽出器が見つかりません。Notebook のホストで atd dev --build を実行してイメージを更新してください')
    mdb = confined(folder, 'nvidia/cuvslam_map/data.mdb', exists=False)
    tum = confined(folder, 'nvidia/poses/keyframe_pose_optimized.tum', exists=False)
    for path in (mdb, tum):
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f'保存地図に {path.name} がありません')
    return mdb, tum


def status(folder, document):
    try:
        inputs(folder, document)
    except (OSError, ValueError) as exc:
        return dict(ready=False, issue=str(exc))
    return dict(ready=True)


def payload(store, key, revision):
    document = store.load_map(key)
    if document['revision'] != revision:
        raise ValueError('地図 revision が変わりました。再読み込みしてください')
    inputs(store.folder(key), document)
    return dict(id=key, revision=revision)


def prepare(folder, document, task):
    """非公開の作業地図またはロック下で呼び出し、map.json の公開は呼び出し元で行う。"""
    key = document['id']
    mdb, tum = inputs(folder, document)
    task.log('cuVSLAM 保存地図のコピーから特徴点を読み、最適化済み軌跡と照合しています')
    cloud = extract_landmarks(mdb, tum, EXTRACTOR, map_id=key, check=task.check, work_dir=folder.parent)
    provenance = cloud['provenance']
    captures = confined(folder, 'hdmap/captures', exists=False)
    captures.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix='.partial-', dir=captures))
    published = captures / uuid.uuid4().hex
    try:
        atomic_json(stage / 'cloud.json', cloud)
        atomic_json(stage / 'manifest.json', dict(
            schema='atd.landmarks.v1', created=time.time(), **provenance))
        task.check()
        os.rename(stage, published)
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    document['source'].update(pointcloud_status='ready', pointcloud_method='map_extractor',
                              point_count=cloud['source_count'], capture_relative=published.relative_to(folder).as_posix())
    document['source'].pop('landmark_issue', None)
    return published


def execute(store, task, request):
    key = request['id']
    with store.lock('map-' + key):
        document = store.load_map(key)
        if document['revision'] != request['revision'] or document['id'] != key:
            raise ValueError('地図の状態が変わりました。再読み込みしてください')
        folder = store.folder(key)
        published = prepare(folder, document, task)
        try:
            document.update(revision=document['revision'] + 1, updated=time.time())
            task.check()
            atomic_json(folder / 'hdmap/map.json', document)
        except BaseException:
            if store.load_map(key)['source'].get('capture_relative') != document['source']['capture_relative']:
                shutil.rmtree(published)
            raise
    return dict(map=key, revision=document['revision'], pointcloud_ready=True,
                point_count=document['source']['point_count'])
