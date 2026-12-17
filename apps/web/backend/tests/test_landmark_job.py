from pathlib import Path
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from atd_api import landmarks, offline
from atd_api.jobs import Cancelled
from atd_api.main import create_app
from atd_api.store import atomic_json, read_json
from atd_api.worker import execute


@pytest.fixture
def case(tmp_path, monkeypatch):
    app = create_app(tmp_path / 'empty', tmp_path / 'results')
    exe = tmp_path / 'map_extractor'
    exe.write_text('#!/bin/sh\nexit 1\n')
    exe.chmod(0o700)
    monkeypatch.setattr(landmarks, 'EXTRACTOR', exe)
    fixture = dict(frame='map', points=[[1, 2, 3]], trajectory=[[4, 5, 6]], source_count=1, display_stride=1,
                   provenance=dict(method='map_extractor', map_id='course', localized_in_existing_map=False,
                                   source_mdb_sha256='a' * 64, trajectory_sha256='b' * 64, basis='legacy', keyframes=1))
    monkeypatch.setattr(landmarks, 'extract_landmarks', Mock(return_value=fixture))
    return app, app.state.store


def outputs(folder):
    for filename in ('cuvslam_map/data.mdb', 'poses/keyframe_pose_optimized.tum'):
        file = folder / filename
        file.parent.mkdir(parents=True)
        file.write_bytes(b'example')


def pending(store):
    doc = offline.blank('course')
    doc['source'] = dict(kind='nvidia_offline', pointcloud_status='pending', mapping_options=dict(ground_constraint=True))
    root = store.maps_root / 'course'
    outputs(root / 'nvidia')
    atomic_json(root / 'hdmap/map.json', doc)
    return root


def test_direct_landmarks_are_not_replay_or_vgl(case):
    app, store = case
    folder = pending(store)
    app.state.jobs.start = Mock(return_value=dict(id='test'))
    with TestClient(app) as client:
        options = client.get('/api/maps/course/capture').json()
        assert not options['ready'] and not options['vgl_ready'] and options['landmarks']['ready']
        url = '/api/maps/course/landmarks'
        assert client.post(url, json={'revision': 2}).status_code == 400
        assert client.post(url, json={'revision': 1, 'extractor': '/tmp/custom'}).status_code == 422
        assert client.post(url, json={'revision': 1}).json() == dict(id='test')
        action, payload, resources, _ = app.state.jobs.start.call_args.args
        assert action == 'landmarks' and resources == ['map:course', 'offline-mapping']
        result = execute(store, Mock(), action, payload)
        assert result == dict(map='course', revision=2, pointcloud_ready=True, point_count=1)
        data = client.get('/api/maps/course/cloud').json()
        assert data['points'] == [[1, 2, 3]] and data['trajectory'] == [[4, 5, 6]]
        assert not data['provenance']['localized_in_existing_map']
        assert client.post(url, json={'revision': 2}).status_code == 400
        assert not store.live_reference('course')['map_sha256']
    source = store.load_map('course')['source']
    dest = folder / source['capture_relative']
    assert read_json(dest / 'manifest.json')['schema'] == 'atd.landmarks.v1'
    assert not (dest / 'snapshot.json').exists()
    with pytest.raises(ValueError, match='変わりました'):
        execute(store, Mock(), action, payload)


@pytest.mark.parametrize('failure', ['cancel', 'invalid_axes', 'write', 'missing', 'old', 'symlink'])
def test_failed_direct_job_never_publishes(case, monkeypatch, failure):
    _, store = case
    folder = pending(store)
    task = Mock()
    if failure == 'cancel':
        task.check.side_effect = [None, Cancelled('stop')]
    if failure == 'invalid_axes':
        landmarks.extract_landmarks.side_effect = ValueError('bad axes')
    if failure == 'write':
        monkeypatch.setattr(landmarks, 'atomic_json', Mock(side_effect=[None, None, OSError('full')]))
    if failure == 'missing':
        landmarks.EXTRACTOR.unlink()
    if failure == 'old':
        doc = store.load_map('course')
        del doc['source']['mapping_options']
        atomic_json(folder / 'hdmap/map.json', doc)
    if failure == 'symlink':
        f = folder / 'nvidia/cuvslam_map/data.mdb'
        f.unlink()
        f.symlink_to(landmarks.EXTRACTOR)
    before = store.load_map('course')
    with pytest.raises((ValueError, Cancelled, OSError)):
        landmarks.execute(store, task, dict(id='course', revision=1))
    assert before == store.load_map('course')
    assert not list((folder / 'hdmap/captures').glob('*'))


@pytest.mark.parametrize('state', ['auto', 'failed', 'skip'])
def test_first_pass_landmarks(case, monkeypatch, state):
    app, store = case
    monkeypatch.setattr(offline.shutil, 'which', lambda _: '/opt/ros/lyrical/bin/ros2')
    bag = store.record_root / 'one'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('fixture')
    if state == 'failed':
        landmarks.extract_landmarks.side_effect = ValueError('bad axes')
    app.state.jobs.start = Mock(return_value=dict(id='test'))
    with TestClient(app) as client:
        resp = client.post('/api/maps/build', json=dict(id='course', bag='one', extract_landmarks=state!='skip'))
        assert resp.status_code == 200
        action, payload, _, _ = app.state.jobs.start.call_args.args
    task = Mock()
    def run(argv, **kwargs):
        assert argv[:4] == ['ros2', 'run', 'isaac_mapping_ros', 'create_map_offline.py']
        outputs(Path(next(s.split('=', 1)[1] for s in argv if s.startswith('--base_output_folder='))))
    task.run.side_effect = run
    result = execute(store, task, action, payload)
    assert task.run.call_count == 1
    assert result['cuvslam_ready'] and result['pointcloud_ready'] == (state == 'auto')
    assert landmarks.extract_landmarks.call_count == (state != 'skip')
    doc = store.load_map('course')
    assert doc['revision'] == 1
    assert doc['source']['pointcloud_status'] == ('ready' if state == 'auto' else 'pending')
    if state == 'failed':
        assert doc['source']['landmark_issue'] == 'bad axes'
        assert landmarks.status(store.folder('course'),doc)['ready']
