"""Notebook の手動走行・地図作成用の保存資産を、Web とホスト CLI から読み取り専用で調べる。"""
import hashlib
import json
import os
from pathlib import Path
import re
import stat

from apps.web.backend.src.atd_api.connection import DEFAULT_CONNECTION, connection
from apps.web.processing.atd_processing.vgl_assets import validate_map_layout
from ros2_ws.src.atd_planning.atd_planning.core import LINE_KEYS, ReferenceLine
from tools.vgl.bundle import validate_id


STEPS = {
    'connection': ('Jetson の接続先設定', 'Notebook の「接続設定」で Jetson の SSH 接続先と保存先を設定します。'),
    'bag': ('Notebook の記録データ', 'Jetson で地図用の記録を停止し、Notebook の「データ転送」で bag を受信します。'),
    'cuvslam': ('cuVSLAM 地図の保存', '「地図」の「rosbag から地図を作成」で地図用の bag を選びます。'),
    'vgl': ('VGL 地図の準備', '同じ地図で VGL モデルを選択し、VGL 地図を準備します。'),
    'pointcloud': ('編集用点群の取得', '「地図とライン」で保存地図から「特徴点を直接抽出」を実行します。'),
    'line': ('速度付き走行ラインの保存', '「地図」で境界や編集点を入力し、Centerline・Raceline・Customline のいずれかを生成して保存します。'),
}
MAP_STEPS = ('cuvslam', 'vgl', 'pointcloud', 'line')
MCAP_MAGIC = b'\x89MCAP0\r\n'


def _step(key, state, detail):
    title, action = STEPS[key]
    return dict(id=key, title=title, state=state, detail=detail, action=action)


def _check(key, inspect, *args):
    try:
        return _step(key, 'ready', inspect(*args))
    except FileNotFoundError as error:
        return _step(key, 'pending', f'{error.filename} がありません。')
    except ValueError as error:
        return _step(key, 'pending', str(error))
    except OSError as error:
        return _step(key, 'unknown', str(error))


def _path(root, relative):
    if not isinstance(relative, (str, Path)) or not str(relative):
        raise ValueError('資産の相対パスを確認できません。')
    relative = Path(relative)
    if relative.is_absolute() or '..' in relative.parts or not relative.parts:
        raise ValueError('資産の相対パスが不正です。')
    path = root
    for part in relative.parts:
        path = path / part
        if path.is_symlink():
            raise ValueError(f'{path} はシンボリックリンクです。')
    return path


def _file(path):
    info = path.stat()
    if path.is_symlink() or not stat.S_ISREG(info.st_mode) or not info.st_size:
        raise ValueError(f'{path} に非空の通常ファイルが必要です。')
    return path


def _document(path):
    with _file(path).open(encoding='utf-8') as stream:
        data = json.load(stream)
    if not isinstance(data, dict):
        raise ValueError(f'{path} の形式が不正です。')
    return data


def _connection(results):
    profile = connection(dict(DEFAULT_CONNECTION, **_document(_path(results, 'runs/web/connection.json'))))
    return f"{profile['user']}@{profile['host']} を設定済みです。通信状態は Jetson の欄で確認できます。"


def _recorded(bag):
    metadata = _file(_path(bag, 'metadata.yaml'))
    try:
        from ros2_ws.src.atd_mapping.atd_mapping.bag_inputs import load_metadata
    except ImportError as error:
        raise OSError('bag の照合に PyYAML が必要です。Notebook の Web 環境を準備してください。') from error
    try:
        info = load_metadata(bag)
    except ValueError as error:
        if isinstance(error.__cause__, OSError):
            raise error.__cause__
        raise
    files = info.get('relative_file_paths')
    if (info.get('storage_identifier') != 'mcap' or not isinstance(files, list) or not files
            or any(not isinstance(name, str) or Path(name).suffix != '.mcap' for name in files)
            or len(set(files)) != len(files)):
        raise ValueError('metadata.yaml の MCAP 分割ファイル一覧が不正です。')
    count = info.get('message_count')
    if type(count) is not int or count <= 0 or sum(t['message_count'] for t in info['topics_with_message_count']) != count:
        raise ValueError('metadata.yaml の記録件数を確認できません。')
    entries = info.get('files')
    if entries is not None and (not isinstance(entries, list)
            or any(not isinstance(item, dict) or not isinstance(item.get('path'), str) for item in entries)
            or sorted(item['path'] for item in entries) != sorted(files)):
        raise ValueError('metadata.yaml 内の分割ファイル一覧が一致しません。')
    for name in files:
        path = _file(_path(bag, name))
        with path.open('rb') as stream:
            if os.fstat(stream.fileno()).st_size <= 2 * len(MCAP_MAGIC) or stream.read(len(MCAP_MAGIC)) != MCAP_MAGIC:
                raise ValueError(f'{name} の MCAP の先頭・サイズが不正です。')
            stream.seek(-len(MCAP_MAGIC), os.SEEK_END)
            if stream.read() != MCAP_MAGIC:
                raise ValueError(f'{name} の MCAP の末尾が不正です。')
    return metadata


def _raise(error):
    raise error


def _bag(records, source):
    if source is not None:
        path = _path(records, source.get('bag'))
        with _recorded(path).open('rb') as stream:
            if hashlib.file_digest(stream, 'sha256').hexdigest() != source.get('metadata_sha256'):
                raise ValueError(f'{path.name} の metadata.yaml が地図作成時の記録と一致しません。')
        return f"元 bag {source['bag']} の MCAP と metadata.yaml を確認しました。"
    issue = None
    for directory, dirs, files in os.walk(records, onerror=_raise):
        folder = Path(directory)
        dirs[:] = sorted(d for d in dirs if not d.startswith('.') and not (folder / d).is_symlink())
        if 'metadata.yaml' in files:
            dirs.clear()
            try:
                _recorded(folder)
            except (FileNotFoundError, ValueError) as error:
                issue = f'{folder.relative_to(records)} の記録を確認してください。{error}'
                continue
            return f'{folder.relative_to(records)} の MCAP と metadata.yaml を確認しました。'
    raise ValueError(issue or 'Notebook に記録済み MCAP bag が見つかりません。')


def _cuvslam(folder, doc):
    source = doc['source']
    if (doc.get('id') != folder.name or doc.get('frame') != 'map'
            or not isinstance(source.get('bag'), str) or not source['bag']
            or not re.fullmatch(r'[0-9a-f]{64}', str(source.get('metadata_sha256', '')))):
        raise ValueError('地図の ID・座標系・元 bag の識別情報を確認できません。')
    slam = _path(folder, 'nvidia/cuvslam_map')
    if not any(p.suffix == '.mdb' and not p.is_symlink() and p.is_file() and p.stat().st_size for p in slam.iterdir()):
        raise ValueError('cuVSLAM の非空の .mdb が見つかりません。')
    return f'{folder.name} の cuVSLAM 地図を確認しました。'


def _vgl(folder):
    marker = _document(_path(folder, 'vgl.json'))
    fingerprint = marker.get('cuvslam_sha256')
    if (marker.get('status') != 'complete' or not marker.get('transaction_id')
            or not isinstance(fingerprint, dict) or not any(name.endswith('.mdb') for name in fingerprint)
            or not all(re.fullmatch(r'[0-9a-f]{64}', str(sha)) for sha in fingerprint.values())
            or not re.fullmatch(r'[0-9a-f]{64}', str(marker.get('bundle_sha256', '')))):
        raise ValueError('VGL 地図の準備完了記録がありません。')
    slam = _path(folder, 'nvidia/cuvslam_map')
    for name in fingerprint:
        if name.endswith('.mdb'):
            _file(_path(slam, name))
    validate_map_layout(_path(folder, 'nvidia/cuvgl_map'), _path(folder, 'vgl_runtime_config'))
    return f'{folder.name} の VGL 完了記録と地図ファイルを確認しました。'


def _pointcloud(folder, source):
    relative = source.get('capture_relative')
    if (source.get('pointcloud_status') != 'ready' or not isinstance(relative, str)
            or not relative.startswith('hdmap/captures/')):
        raise ValueError('この地図の点群は未取得です。')
    capture = _path(folder, relative)
    manifest = _document(_path(capture, 'manifest.json'))
    if source.get('pointcloud_method') == 'map_extractor':
        if (manifest.get('schema') != 'atd.landmarks.v1' or manifest.get('map_id') != folder.name
                or manifest.get('method') != 'map_extractor'
                or manifest.get('localized_in_existing_map') is not False):
            raise ValueError('特徴点の出典を確認できません。')
        for name, field in (('cuvslam_map/data.mdb', 'source_mdb_sha256'),
                            ('poses/keyframe_pose_optimized.tum', 'trajectory_sha256')):
            with _file(_path(folder, 'nvidia/' + name)).open('rb') as stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != manifest.get(field):
                    raise ValueError('特徴点の作成元と保存地図・最適化済み軌跡が一致しません。')
        _file(_path(capture, 'cloud.json'))
        return f'{folder.name} の保存地図から直接抽出した特徴点を確認しました。'
    vgl = _document(_path(folder, 'vgl.json'))
    if (manifest.get('schema') != 'atd.capture.v1' or manifest.get('map_id') != folder.name
            or manifest.get('bag_metadata_sha256') != source.get('metadata_sha256')
            or manifest.get('vgl_transaction') != vgl.get('transaction_id')
            or manifest.get('source_map_sha256') != vgl.get('cuvslam_sha256')):
        raise ValueError('点群の作成元がこの地図・bag・VGL の記録と一致しません。')
    _file(_path(capture, 'cloud.json'))
    return f'{folder.name} の取得済み点群と出典を確認しました。'


def _line(folder, doc):
    for kind in LINE_KEYS:
        try:
            ReferenceLine.from_document(doc, kind)
        except ValueError:
            continue
        return f'{folder.name} に速度プロファイル付きの {kind} が保存されています。'
    raise ValueError('点列・弧長・速度の対応を確認できる走行ラインがありません。')


def _map_folders(maps):
    if not maps.exists():
        return []
    folders = []
    for folder in sorted(maps.iterdir()):
        if folder.is_symlink() or not folder.is_dir():
            continue
        try:
            validate_id(folder.name)
        except ValueError:
            continue
        folders.append(folder)
    return folders


def _map_steps(folders, records, target):
    selected = None
    best = []
    best_rank = (-1, False)
    state = 'pending'
    issue = f'選択した地図 {target} が保存先にありません。' if target else 'bag から作成した NVIDIA 保存地図がありません。'
    for folder in folders:
        if target is not None and folder.name != target:
            continue
        try:
            doc = _document(_path(folder, 'hdmap/map.json'))
        except FileNotFoundError:
            if target:
                issue = f'{target} の hdmap/map.json がありません。'
            continue
        except (OSError, ValueError) as error:
            state, issue = 'unknown', f'{folder.name} の地図を読み取れません。{error}'
            continue
        source = doc.get('source')
        if target and doc.get('id') != target:
            issue = f'{target} の地図 ID が保存先と一致しません。'
            continue
        if not isinstance(source, dict) or source.get('kind') != 'nvidia_offline':
            if target:
                issue = f'{target} に bag から作成した NVIDIA 地図の記録がありません。'
            continue
        steps = []
        for key, inspect, args in (('cuvslam', _cuvslam, (folder, doc)), ('vgl', _vgl, (folder,)),
                                   ('pointcloud', _pointcloud, (folder, source)), ('line', _line, (folder, doc))):
            previous = steps[-1] if steps else None
            if key == 'pointcloud' and source.get('pointcloud_method') == 'map_extractor':
                previous = steps[0]  # 保存地図の直接抽出は VGL の状態に依存しない。
            if previous and previous['state'] != 'ready':
                steps.append(_step(key, previous['state'], f'{folder.name} の前の準備段階から確認してください。'))
            else:
                steps.append(_check(key, inspect, *args))
        score = sum(step['state'] == 'ready' for step in steps)
        if score > best_rank[0] or (score == best_rank[0] and not best_rank[1]):
            bag = _check('bag', _bag, records, source)
            rank = (score, bag['state'] == 'ready')
            if rank > best_rank:
                selected, best, best_rank = (folder.name, bag), steps, rank
            if rank == (len(MAP_STEPS), True):
                break
    if selected:
        return *selected, best
    return target, None, [_step(key, state, issue) for key in MAP_STEPS]


def notebook_progress(record_root: Path, result_root: Path, map_id: str | None = None) -> dict:
    records, results = Path(record_root), Path(result_root)
    if map_id is not None:
        validate_id(map_id)
    folders = []
    try:
        folders = _map_folders(_path(results, 'maps'))
        selected, bag, steps = _map_steps(folders, records, map_id)
    except (OSError, ValueError) as error:
        selected, bag, steps = map_id, None, [_step(key, 'unknown', str(error)) for key in MAP_STEPS]
    if map_id is not None:
        detail = f'選択した地図 {map_id} とその元 bag の進捗です。'
        if bag is None:
            bag = _step('bag', steps[0]['state'], f'{map_id} の元 bag を特定できません。{steps[0]["detail"]}')
            bag['action'] = '対象地図の選択と保存先を確認し、元 bag から作成した地図を指定してください。'
    else:
        detail = (f'保存手順が最も進んだ地図 {selected} とその元 bag を表示しています。' if selected
                  else 'Notebook の記録・結果保存先を確認しました。')
        if bag is None:
            bag = _check('bag', _bag, records, None)
    return dict(host='notebook', available=True, map_id=selected, map_ids=[folder.name for folder in folders],
                detail=detail, steps=[_check('connection', _connection, results), bag, *steps])
