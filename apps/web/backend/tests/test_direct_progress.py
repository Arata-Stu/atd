import hashlib

import pytest

from atd_api.store import atomic_json, read_json


@pytest.fixture
def direct_map(tmp_path):
    folder = tmp_path / 'maps/course'
    source = dict(kind='nvidia_offline', bag='run', metadata_sha256='a' * 64, pointcloud_status='ready',
                  pointcloud_method='map_extractor', capture_relative='hdmap/captures/direct')
    line = dict(points=[[0, 0], [2, 0]], profile=[[0, 0, 0, 0, 0, .1, 0], [2, 2, 0, 0, 0, .2, 0]])
    atomic_json(folder / 'hdmap/map.json', dict(id='course', frame='map', source=source, closed=False,
                                                lines={'custom': line}))
    capture = folder / source['capture_relative']
    manifest = dict(schema='atd.landmarks.v1', map_id='course', method='map_extractor',
                    localized_in_existing_map=False)
    for name, field in (('cuvslam_map/data.mdb', 'source_mdb_sha256'),
                        ('poses/keyframe_pose_optimized.tum', 'trajectory_sha256')):
        path = folder / 'nvidia' / name
        path.parent.mkdir(parents=True)
        path.write_bytes(name.encode())
        manifest[field] = hashlib.sha256(path.read_bytes()).hexdigest()
    atomic_json(capture / 'manifest.json', manifest)
    atomic_json(capture / 'cloud.json', dict(points=[[1, 2, 3]]))
    return folder


def _states(tmp_path):
    from tools.setup_progress.notebook import notebook_progress
    report = notebook_progress(tmp_path / 'records', tmp_path, 'course')
    return {step['id']: step['state'] for step in report['steps']}


def test_direct_landmarks_and_line_do_not_require_vgl(tmp_path, direct_map):
    assert _states(tmp_path) == dict(connection='pending', bag='pending', cuvslam='ready',
                                     vgl='pending', pointcloud='ready', line='ready')
    assert not (direct_map / 'vgl.json').exists()


@pytest.mark.parametrize('target', ['nvidia/cuvslam_map/data.mdb', 'nvidia/poses/keyframe_pose_optimized.tum',
                                    'hdmap/captures/direct/cloud.json', 'hdmap/captures/direct/manifest.json'])
def test_direct_landmarks_must_match_saved_assets(tmp_path, direct_map, target):
    path = direct_map / target
    if path.name == 'manifest.json':
        atomic_json(path, dict(read_json(path), localized_in_existing_map=True))
    elif path.name == 'cloud.json':
        path.unlink()
    else:
        path.write_bytes(b'changed')
    states = _states(tmp_path)
    assert states['cuvslam'] == 'ready'
    assert states['pointcloud'] == states['line'] == 'pending'
