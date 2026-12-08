import hashlib
import json

import pytest
from fastapi.testclient import TestClient

from atd_api import jetson_bridge
from atd_api.main import create_app
from atd_api.store import atomic_json
from atd_processing.vgl_assets import CONFIG_FILES


def states(report):
    return {step['id']: step['state'] for step in report['steps']}


def test_empty_storage_and_unreachable_jetson_are_independent_and_read_only(tmp_path, monkeypatch):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    before = set(tmp_path.rglob('*'))
    with monkeypatch.context() as local:
        def unexpected_ssh(*args):
            raise AssertionError('Notebook の確認で SSH は実行しません')
        local.setattr(jetson_bridge, 'request', unexpected_ssh)
        data = client.get('/api/setup/progress/notebook').json()
    assert data['available'] and not data['map_id']
    assert set(states(data).values()) == {'pending'}
    remote = client.get('/api/setup/progress/jetson').json()
    assert remote['available'] is False and remote['steps'] == [] and '設定' in remote['detail']
    assert client.post('/api/setup/progress/notebook').status_code == 405
    assert client.post('/api/setup/progress/jetson').status_code == 405
    assert set(tmp_path.rglob('*')) == before

    client.app.state.store.save_connection(dict(host='jetson.local'))
    configured = client.get('/api/setup/progress/notebook').json()
    def unavailable(connection, path):
        raise jetson_bridge.BridgeUnavailable('SSH タイムアウト')
    monkeypatch.setattr(jetson_bridge, 'request', unavailable)
    assert 'タイムアウト' in client.get('/api/setup/progress/jetson').json()['detail']
    assert client.get('/api/setup/progress/notebook').json() == configured
    atomic_json(client.app.state.store.state_root / 'connection.json', ['broken'])
    assert not client.get('/api/setup/progress/jetson').json()['available']


def test_jetson_read_only_snapshot(tmp_path, monkeypatch):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    client.app.state.store.save_connection(dict(host='jetson.local'))
    steps = [dict(id='vehicle_tf', title='車体 TF', state='ready', detail='保存済み', action='車両設定で確認します。')]
    def connected(connection, path):
        assert connection['host'] == 'jetson.local' and path == '/setup/progress'
        return dict(steps=steps, identity={'environment': 'jetson'})
    monkeypatch.setattr(jetson_bridge, 'request', connected)
    remote = client.get('/api/setup/progress/jetson').json()
    assert remote['available'] and remote['host'] == 'jetson' and remote['steps'] == steps
    assert states(client.get('/api/setup/progress/notebook').json())['connection'] == 'ready'
    monkeypatch.setattr(jetson_bridge, 'request', lambda *args: dict(identity={'environment': 'gazebo'}, steps=steps))
    assert not client.get('/api/setup/progress/jetson').json()['available']


def test_map_bag_and_line_belong_to_one_saved_map(tmp_path):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    store = client.app.state.store
    url = '/api/setup/progress/notebook'
    # 手動地図や隠れたダウンロード領域を初回の準備完了に数えない。
    store.create_map('sample')
    bag = store.record_root / '.atd-pull-test/bag'
    bag.mkdir(parents=True)
    metadata = dict(storage_identifier='mcap', relative_file_paths=['record.mcap', 'split.mcap'], message_count=2,
                    topics_with_message_count=[dict(topic_metadata=dict(name='/test', type='std_msgs/msg/Int32'), message_count=2)])
    atomic_json(bag / 'metadata.yaml', dict(rosbag2_bagfile_information=metadata))
    metadata_sha256 = hashlib.sha256((bag / 'metadata.yaml').read_bytes()).hexdigest()
    magic = b'\x89MCAP0\r\n'
    (bag / 'record.mcap').write_bytes(magic + b'payload' + magic)
    assert set(states(client.get(url).json()).values()) == {'pending'}
    bag.rename(store.record_root / 'run')
    assert states(client.get(url).json())['bag'] == 'pending'
    (store.record_root / 'run/split.mcap').write_bytes(magic + b'unclosed split')
    assert states(client.get(url).json())['bag'] == 'pending'
    (store.record_root / 'run/split.mcap').write_bytes(magic + b'split' + magic)
    assert states(client.get(url).json())['bag'] == 'ready'

    a, b = (store.maps_root / name for name in ('map-a', 'map-b'))
    source = dict(kind='nvidia_offline', bag='run', metadata_sha256=metadata_sha256,
                  pointcloud_status='ready', capture_relative='hdmap/captures/one')
    line = dict(points=[[0, 0], [2, 0]], profile=[[0, 0, 0, 0, 0, .1, 0], [2, 2, 0, 0, 0, .2, 0]])
    for folder in (a, b):
        doc = dict(id=folder.name, frame='map', closed=False, source=source, lines={'custom': line} if folder == b else {})
        atomic_json(folder / 'hdmap/map.json', doc)
        database = folder / 'nvidia/cuvslam_map/data.mdb'
        database.parent.mkdir(parents=True)
        database.write_bytes(b'map')
    fingerprint = {'data.mdb': hashlib.sha256(b'map').hexdigest()}
    atomic_json(a / 'vgl.json', dict(status='complete', transaction_id='t1', cuvslam_sha256=fingerprint,
                                     bundle_sha256='2' * 64))
    atomic_json(a / 'nvidia/cuvgl_map/keyframes/frames_meta.json', {})
    (a / 'nvidia/cuvgl_map/bow_index.pb').write_bytes(b'index')
    vocabulary = a / 'nvidia/cuvgl_map/vocabulary'
    vocabulary.mkdir()
    (vocabulary / 'vocab').write_bytes(b'vocab')
    (a / 'vgl_runtime_config').mkdir()
    for name in CONFIG_FILES:
        (a / 'vgl_runtime_config' / name).write_text('config')
    manifest = a / source['capture_relative'] / 'manifest.json'
    capture = dict(schema='atd.capture.v1', map_id=a.name, bag_metadata_sha256=source['metadata_sha256'],
                   vgl_transaction='t1', source_map_sha256=fingerprint)
    atomic_json(manifest, capture)
    atomic_json(manifest.parent / 'cloud.json', {'points': [[0, 0, 0]]})
    report = client.get(url).json()
    assert report['map_ids'] == ['map-a', 'map-b', 'sample']
    assert report['map_id'] == a.name and states(report) == dict(
        connection='pending', bag='ready', cuvslam='ready', vgl='ready', pointcloud='ready', line='pending')
    def select(name):
        response = client.get(url, params={'map_id': name})
        assert response.status_code == 200
        return response.json()

    pinned = select(b.name)
    assert pinned['map_id'] == b.name and states(pinned) == dict(
        connection='pending', bag='ready', cuvslam='ready', vgl='pending', pointcloud='pending', line='pending')
    # 選択した地図の元 bag が欠けても、同じ一覧にある別の地図の bag を代用しない。
    b_doc = json.loads((b / 'hdmap/map.json').read_text())
    b_doc['source']['bag'] = 'missing-run'
    atomic_json(b / 'hdmap/map.json', b_doc)
    assert states(select(b.name))['bag'] == 'pending'
    assert states(select(a.name))['bag'] == 'ready'
    empty = store.maps_root / 'new-map'
    empty.mkdir()
    for name in ('sample', empty.name):
        incomplete = select(name)
        assert incomplete['map_id'] == name and name in incomplete['map_ids']
        assert set(states(incomplete).values()) == {'pending'}
    empty.rmdir()
    deleted = select(empty.name)
    assert deleted['map_id'] == empty.name and empty.name not in deleted['map_ids']
    assert set(states(deleted).values()) == {'pending'}
    assert all('保存先にありません' in step['detail'] for step in deleted['steps'] if step['id'] != 'connection')
    for invalid in ('', '../other', 'a/b'):
        assert client.get(url, params={'map_id': invalid}).status_code == 400
    document = json.loads((a / 'hdmap/map.json').read_text())
    document['lines'] = {'custom': line}
    atomic_json(a / 'hdmap/map.json', document)
    assert states(client.get(url).json())['line'] == 'ready'
    (store.record_root / 'run/metadata.yaml').write_text('changed')
    assert states(client.get(url).json())['bag'] == 'pending'
    atomic_json(manifest, dict(capture, map_id='elsewhere'))
    assert states(client.get(url).json())['pointcloud'] == 'pending'


@pytest.mark.parametrize('has_line', [True, False])
def test_tied_maps_prefer_verified_bag_without_checking_later_ties(tmp_path, monkeypatch, has_line):
    from tools.setup_progress import notebook
    maps = tmp_path / 'maps'
    for name in ('a', 'b', 'c'):
        atomic_json(maps / name / 'hdmap/map.json', dict(source=dict(kind='nvidia_offline', bag=name)))
    for check in ('_cuvslam', '_vgl', '_pointcloud'):
        monkeypatch.setattr(notebook, check, lambda *args: '保存済み')

    def line(*args):
        if not has_line:
            raise ValueError('未生成')
        return '保存済み'

    inspected = []
    def bag(records, source):
        inspected.append(source['bag'])
        if source['bag'] == 'a':
            raise FileNotFoundError('元 bag がありません')
        return '元 bag の照合済み'

    monkeypatch.setattr(notebook, '_bag', bag)
    monkeypatch.setattr(notebook, '_line', line)
    report = notebook.notebook_progress(tmp_path / 'records', tmp_path)
    assert report['map_id'] == 'b' and states(report)['bag'] == 'ready'
    assert inspected == ['a', 'b']


def test_unknown_prerequisite_leaves_later_map_steps_unknown(tmp_path, monkeypatch):
    from tools.setup_progress import notebook
    atomic_json(tmp_path / 'maps/course/hdmap/map.json', dict(source=dict(kind='nvidia_offline', bag='run')))
    def denied(folder, doc):
        raise PermissionError('地図を読み取れません')
    monkeypatch.setattr(notebook, '_cuvslam', denied)
    progress = states(notebook.notebook_progress(tmp_path / 'records', tmp_path))
    assert all(progress[key] == 'unknown' for key in notebook.MAP_STEPS)
