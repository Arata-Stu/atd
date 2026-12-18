from hashlib import sha256
import struct
from pathlib import Path
from shutil import copyfile
from types import SimpleNamespace

from fastapi.testclient import TestClient
import numpy as np
import pytest

from atd_api import occupancy, worker
from atd_api.main import create_app
from atd_api.offline import blank
from atd_api.store import atomic_json, read_json
from atd_processing.dense_pointcloud import export_pointcloud
from atd_processing.occupancy_metadata import publish_metadata
from atd_processing.realsense_map_depth import REQUIRED_TOPICS


def read_xyz_pcd(path):
    header, data = path.read_bytes().split(b'DATA binary\n', maxsplit=1)
    assert b'FIELDS x y z\nSIZE 4 4 4\n' in header
    points = np.frombuffer(data, dtype='<f4').reshape(-1, 3)
    assert f'POINTS {len(points)}\n'.encode() in header
    return points


def test_realsense_jobs_use_recorded_depth_and_keep_foundationstereo_pcd(tmp_path, monkeypatch):
    import yaml

    app = create_app(tmp_path / 'record', tmp_path / 'results', tmp_path / 'static')
    client = TestClient(app)
    store = app.state.store
    bag = store.record_root / 'source'
    bag.mkdir(parents=True)
    metadata = bag / 'metadata.yaml'

    def record_topics(names):
        metadata.write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
            'storage_identifier': 'mcap',
            'topics_with_message_count': [
                {'topic_metadata': {'name': name, 'type': REQUIRED_TOPICS[name]}, 'message_count': 1}
                for name in names],
        }}))
        doc['source']['metadata_sha256'] = sha256(metadata.read_bytes()).hexdigest()
        atomic_json(folder / 'hdmap/map.json', doc)

    doc = dict(blank('track'), source={'kind': 'nvidia_offline', 'bag': 'source',
                                      'inputs': {'left_frame': 'camera_infra1_optical_frame'}})
    folder = store.maps_root / 'track'
    nvidia = folder / 'nvidia'
    frames = nvidia / occupancy.FRAMES
    atomic_json(frames, {'original': 'saved keyframes'})
    (frames.parent / 'left.png').touch()
    (nvidia / 'poses').mkdir()
    (nvidia / 'poses' / 'keyframe_pose_optimized.tum').touch()
    legacy = folder / occupancy.DENSE_DIRECTORY / occupancy.PCD
    atomic_json(legacy.with_name('metadata.json'), dict(frame='map', point_count=1))
    legacy.write_bytes(b'foundationstereo')
    record_topics([])
    monkeypatch.setattr(occupancy.shutil, 'which', lambda _: '/opt/ros/lyrical/bin/ros2')
    monkeypatch.delenv('ISAAC_ROS_WS', raising=False)
    route = '/api/maps/track/dense-pointcloud'
    assert '必要な記録がありません' in client.get(route, params={'depth_source': 'realsense'}).json()['issue']
    record_topics(REQUIRED_TOPICS)
    assert client.get(route, params={'depth_source': 'realsense'}).json()['ready']
    assert client.get(route + '/file', params={'depth_source': 'realsense'}).status_code == 404
    queued = {}

    def start(action, payload, resources, title):
        assert action == 'dense_pointcloud'
        queued.update(payload)
        return {'id': 'job'}

    monkeypatch.setattr(app.state.jobs, 'start', start)
    assert client.post(route, json={'revision': 1, 'depth_source': 'realsense'}).status_code == 200
    assert queued['depth_source'] == 'realsense'

    def external(args, ros=False, env=None):
        if args[0] == '/usr/bin/python3':
            assert ros and Path(args[1]).name == 'realsense_map_depth.py'
            assert args[2:4] == [str(bag), str(frames)]
            assert args[5:7] == ['camera_infra1_optical_frame', 'mcap']
            run = Path(args[4])
            assert (run / 'poses' / 'keyframe_pose_optimized.tum').is_file()
            association = {'matched_keyframes': 3}
            if queued['depth_selection'] == 'cuvslam':
                assert not args[7:]
            else:
                assert args[7:] == [queued['depth_selection']]
                association.update(selection=args[7], interpolated=1)
            atomic_json(run / 'realsense_depth.json', association)
        else:
            assert args[-2:] == ['--steps_to_run', 'occupancy']
            assert not any('foundationstereo' in arg for arg in args)
            run = Path(next(arg.split('=', 1)[1] for arg in args if arg.startswith('--map_dir=')))
            (run / occupancy.MAP_MESH).write_text(
                'ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n'
                'property float y\nproperty float z\nend_header\n1.0 2.0 3.0\n')

    task = SimpleNamespace(check=lambda: None, log=lambda _: None, run=external)
    assert worker.execute(store, task, 'dense_pointcloud', queued)['point_count'] == 1
    status = client.get(route, params={'depth_source': 'realsense'}).json()
    assert status['available_distances_m'] == [4.]
    assert status['cloud']['depth_source'] == 'realsense'
    assert status['cloud']['depth_association'] == {'matched_keyframes': 3}
    assert client.get(route + '/file').content == b'foundationstereo'
    assert client.get(route + '/file', params={'depth_source': 'realsense'}).content.startswith(b'# .PCD')
    assert read_json(frames) == {'original': 'saved keyframes'}
    assert client.get(route, params={'depth_selection': '../outside'}).status_code == 422
    assert client.post(route, json={'revision': 1, 'depth_selection': 'all'}).status_code == 400
    selection = {'depth_source': 'realsense', 'depth_selection': 'all'}
    assert '最適化済み軌跡' in client.get(route, params=selection).json()['issue']
    trajectory = nvidia / 'poses' / 'keyframe_pose_optimized.tum'
    trajectory.write_text('1.0 0 0 0 0 0 0 1\n')
    for mode in ('motion_10cm_5deg', 'motion_5cm_2deg', 'all'):
        selection['depth_selection'] = mode
        before = client.get(route, params=selection).json()
        assert before['ready'] and not before['available_distances_m']
        assert client.get(route + '/file', params=selection).status_code == 404
        assert client.post(route, json={'revision': 1, **selection}).status_code == 200
        assert queued['depth_selection'] == mode
        worker.execute(store, task, 'dense_pointcloud', queued)
        status = client.get(route, params=selection).json()
        assert status['available_distances_m'] == [4.]
        assert status['cloud']['depth_association']['selection'] == status['cloud']['depth_selection'] == mode
        assert status['cloud']['trajectory_sha256'] == sha256(trajectory.read_bytes()).hexdigest()
        variant = folder / 'dense_pointcloud_realsense' / ('4m-' + mode) / occupancy.PCD
        assert client.get(route + '/file', params=selection).content == variant.read_bytes()
        assert client.post(route, json={'revision': 1, **selection}).status_code == 400
        assert client.get(route, params={**selection, 'integration_distance_m': 8}).json()['ready']
    assert client.get(route + '/file').content == b'foundationstereo'
    # Existing A metadata without the new field remains readable.
    old = folder / 'dense_pointcloud_realsense/4m/metadata.json'
    doc = read_json(old)
    doc.pop('depth_selection')
    atomic_json(old, doc)
    assert client.get(route, params={'depth_source': 'realsense'}).json()['cloud'] == doc


def test_nvblox_ascii_mesh_keeps_surface_vertices_in_metric_voxels(tmp_path):
    mesh = tmp_path / 'mesh_before_adjustment.ply'
    mesh.write_text('''ply
format ascii 1.0
element vertex 5
property float x
property float y
property float z
property float nx
property float ny
property float nz
property uchar red
property uchar green
property uchar blue
element face 1
property list uchar int vertex_indices
end_header
0.001 0.001 0.001 0 0 1 255 0 0
0.075 0.025 0.025 0 0 1 0 0 255
0.025 0.025 0.025 0 0 1 0 255 0
-0.025 0.025 0.025 0 0 1 255 255 0
0.025 0.025 0.025 0 0 1 0 255 0
3 2 1 3
''')
    pcd = tmp_path / 'pointcloud_map.pcd'
    result = export_pointcloud(mesh, pcd)
    np.testing.assert_allclose(read_xyz_pcd(pcd), [[-0.025, 0.025, 0.025], [0.025, 0.025, 0.025], [0.075, 0.025, 0.025]])
    assert (result['source_point_count'], result['point_count'], result['voxel_size_m']) == (5, 3, 0.05)
    assert result['bounds_m']['min'] == pytest.approx([-0.025, 0.025, 0.025])
    assert result['bounds_m']['max'] == pytest.approx([0.075, 0.025, 0.025])


@pytest.mark.parametrize(('layout', 'endian'), [('binary_little_endian', '<'), ('binary_big_endian', '>')])
def test_binary_ply_uses_named_xyz_properties(tmp_path, layout, endian):
    mesh = tmp_path / 'source.ply'
    header = (f'ply\nformat {layout} 1.0\nelement vertex 1\nproperty double z\n'
              'property double x\nproperty float y\nproperty uchar red\nend_header\n')
    mesh.write_bytes(header.encode() + struct.pack(endian + 'ddfB', 0.1, 0.3, -0.2, 128))
    pcd = tmp_path / 'pointcloud_map.pcd'
    export_pointcloud(mesh, pcd, voxel_size=0.08)
    np.testing.assert_allclose(read_xyz_pcd(pcd), [[0.3, -0.2, 0.1]])


@pytest.mark.parametrize(('payload', 'message'), [
    ('nan 0 0\n', '有限'),
    ('0 1\n', '読み込めません'),
    ('', '不足'),
])
def test_invalid_ply_does_not_create_pcd(tmp_path, payload, message):
    mesh = tmp_path / 'source.ply'
    mesh.write_text('ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n'
                    'property float y\nproperty float z\nend_header\n' + payload)
    pcd = tmp_path / 'pointcloud_map.pcd'
    with pytest.raises(ValueError, match=message):
        export_pointcloud(mesh, pcd)
    assert not pcd.exists()


def test_existing_pcd_is_preserved(tmp_path):
    mesh = tmp_path / 'source.ply'
    mesh.write_text('ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n'
                    'property float y\nproperty float z\nend_header\n0 0 0\n')
    pcd = tmp_path / 'pointcloud_map.pcd'
    pcd.write_bytes(b'existing')
    with pytest.raises(FileExistsError):
        export_pointcloud(mesh, pcd)
    assert pcd.read_bytes() == b'existing'


def test_dense_map_reuses_mesh_published_by_occupancy_job(tmp_path, monkeypatch):
    app = create_app(tmp_path / 'record', tmp_path / 'results')
    store = app.state.store
    folder = store.maps_root / 'track'
    atomic_json(folder / 'hdmap/map.json', dict(blank('track'), source={'kind': 'nvidia_offline'}))
    nvidia = folder / 'nvidia'
    frames = nvidia / occupancy.FRAMES
    atomic_json(frames, {'image': '/old/map_frames/rectified/left.png'})
    (frames.parent / 'left.png').write_bytes(b'image')
    source_meta = frames.read_bytes()
    pose = nvidia / 'poses/keyframe_pose_optimized.tum'
    pose.parent.mkdir()
    pose.write_text('0 0 0 0 0 0 0 1\n')
    unused = ('edex/stereo.edex', 'map_frames/depth/left.png', 'cuvslam_map/data.mdb', occupancy.MAP_MESH)
    for name in unused:
        path = nvidia / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b'previous run')
    with (nvidia / unused[0]).open('r+b') as stream:
        stream.truncate(64 * 1024 * 1024)
    staged = []
    copy_tree = occupancy._copy_tree

    def stage(source, target, check):
        staged.append(source.relative_to(nvidia).as_posix())
        assert staged[-1] in ('map_frames/rectified', 'poses')
        copy_tree(source, target, check)

    monkeypatch.setattr(occupancy, '_copy_tree', stage)
    engine = tmp_path / 'workspace/isaac_ros_assets/models/foundationstereo/deployable_v2.0/foundationstereo_320x736.engine'
    engine.parent.mkdir(parents=True)
    engine.write_bytes(b'engine')
    monkeypatch.setenv('ISAAC_ROS_WS', str(tmp_path / 'workspace'))
    monkeypatch.setattr(occupancy.shutil, 'which', lambda _: '/opt/ros/lyrical/bin/ros2')

    mesh_data = (b'ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n'
                 b'property float y\nproperty float z\nend_header\n1.0 2.0 3.0\n')
    image_data = b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR' + struct.pack('>II', 20, 30)
    commands = []
    logs = []

    def reconstruct(args, env=None):
        commands.append(args[0])
        if args[0] == 'ros2':
            assert args[-3:] == ['--steps_to_run', 'depth', 'occupancy']
            assert args[args.index('--override') + 1] == 'nvblox.fit_to_z0=false'
            assert 'nvblox.projective_integrator_max_integration_distance_m=4.0' in args
            work = Path(next(arg.split('=', 1)[1] for arg in args if arg.startswith('--map_dir=')))
            image = work / 'map_frames/rectified/left.png'
            assert read_json(work / occupancy.FRAMES)['image'] == str(image)
            assert image.read_bytes() == b'image'
            assert (work / pose.relative_to(nvidia)).read_bytes() == pose.read_bytes()
            assert not any((work / name).exists() for name in unused)
            (work / occupancy.MAP_MESH).write_bytes(mesh_data)
            (work / occupancy.IMAGE).write_bytes(image_data)
            (work / occupancy.YAML).write_text(f'image: {occupancy.IMAGE}\norigin: [0, 0, 0]\nresolution: 0.05\n')
        else:
            assert Path(args[1]).name == 'occupancy_metadata.py'
            publish_metadata(Path(args[2]), Path(args[3]))

    task = SimpleNamespace(check=lambda: None, log=logs.append, run=reconstruct)
    request = {'id': 'track', 'revision': 1}
    assert worker.execute(store, task, 'occupancy', request) == {'map': 'track', 'occupancy_ready': True}
    assert commands == ['ros2', '/usr/bin/python3']
    assert staged == ['map_frames/rectified', 'poses']
    assert frames.read_bytes() == source_meta
    assert (nvidia / unused[0]).stat().st_size == 64 * 1024 * 1024
    assert all((nvidia / name).read_bytes() == b'previous run' for name in unused[1:])
    assert any('作業コピーの準備に' in line for line in logs)
    assert any('FoundationStereo 深度推定と Nvblox 統合に' in line for line in logs)
    overlay = folder / occupancy.DIRECTORY
    mesh = overlay / occupancy.MAP_MESH
    assert mesh.read_bytes() == mesh_data
    reconstruction = read_json(overlay / 'reconstruction.json')
    assert reconstruction['frame'] == 'map'
    assert reconstruction['frames_meta_sha256'] == sha256(frames.read_bytes()).hexdigest()
    assert reconstruction['mesh_sha256'] == sha256(mesh_data).hexdigest()
    assert reconstruction['integration_distance_m'] == 4.

    engine.unlink()
    client = TestClient(app)
    route = '/api/maps/track/dense-pointcloud'
    expected = {'ready': True, 'cloud': None, 'reuse_occupancy_mesh': True, 'available_distances_m': []}
    assert client.get(route).json() == expected
    selected = client.get(route, params={'integration_distance_m': 8}).json()
    assert not selected['ready'] and 'FoundationStereo' in selected['issue']
    manifest = overlay / occupancy.RECONSTRUCTION
    atomic_json(manifest, {k: v for k, v in reconstruction.items() if k != 'integration_distance_m'})
    assert not client.get(route).json()['ready']
    atomic_json(manifest, reconstruction)
    mesh.write_bytes(mesh_data.replace(b'1.0 2.0 3.0', b'2.0 2.0 3.0'))
    with pytest.raises(ValueError, match='FoundationStereo'):
        worker.execute(store, task, 'dense_pointcloud', request)
    assert client.get(route + '/file').status_code == 404
    mesh.write_bytes(mesh_data)
    original_frames = frames.read_bytes()
    atomic_json(frames, {'image': '/old/map_frames/rectified/left.png', 'updated': True})
    assert client.get(route).json()['ready'] is False
    frames.write_bytes(original_frames)
    assert client.get(route).json() == expected

    logs.clear()
    assert worker.execute(store, task, 'dense_pointcloud', request) == {'map': 'track', 'point_count': 1}
    assert commands == ['ros2', '/usr/bin/python3']
    assert '地面合わせ前メッシュを再利用します' in logs[0]
    np.testing.assert_array_equal(read_xyz_pcd(folder / occupancy.DENSE_DIRECTORY / occupancy.PCD), [[1, 2, 3]])
    assert client.get('/api/maps/track/occupancy/image').content == image_data
    assert client.get('/api/maps/track/occupancy').json()['overlay']['integration_distance_m'] == 4.
    assert client.get(route).json()['cloud']['integration_distance_m'] == 4.
    assert mesh.read_bytes() == mesh_data


@pytest.mark.parametrize('mesh_generated', [True, False])
def test_dense_map_job_requires_new_unadjusted_mesh(tmp_path, monkeypatch, mesh_generated):
    app = create_app(tmp_path / 'record', tmp_path / 'results')
    store = app.state.store
    folder = store.maps_root / 'track'
    atomic_json(folder / 'hdmap/map.json', dict(blank('track'), source={'kind': 'nvidia_offline'}))
    source = folder / 'nvidia'
    frames = source / occupancy.FRAMES
    atomic_json(frames, {'image': '/old/map_frames/rectified/left.png'})
    (frames.parent / 'left.png').write_bytes(b'image')
    stale = source / occupancy.MAP_MESH
    stale.write_text('stale mesh')

    overlay = folder / occupancy.DIRECTORY
    atomic_json(overlay / 'overlay.json', {'frame': 'map'})
    (overlay / occupancy.IMAGE).write_bytes(b'existing grid')
    engine = tmp_path / 'workspace/isaac_ros_assets/models/foundationstereo/deployable_v2.0/foundationstereo_320x736.engine'
    engine.parent.mkdir(parents=True)
    engine.write_bytes(b'engine')
    monkeypatch.setenv('ISAAC_ROS_WS', str(tmp_path / 'workspace'))
    monkeypatch.setattr(occupancy.shutil, 'which', lambda _: '/opt/ros/lyrical/bin/ros2')

    calls = []
    def start(action, payload, resources, title):
        calls.append((action, payload, resources))
        return {'id': 'dense-job'}

    def reconstruct(args, env=None):
        assert args[-3:] == ['--steps_to_run', 'depth', 'occupancy']
        assert args[args.index('--override') + 1] == 'nvblox.fit_to_z0=false'
        distance = args[args.index('--override', args.index('--override') + 1) + 1]
        assert distance in ('nvblox.projective_integrator_max_integration_distance_m=4.0',
                            'nvblox.projective_integrator_max_integration_distance_m=8.0')
        assert env['ROS_DOMAIN_ID'] == str(occupancy.DOMAIN)
        work = Path(next(arg.split('=', 1)[1] for arg in args if arg.startswith('--map_dir=')))
        assert read_json(work / occupancy.FRAMES)['image'] == str(work / 'map_frames/rectified/left.png')
        assert not (work / occupancy.MAP_MESH).exists()
        adjusted = work / 'mesh.ply'
        adjusted.write_text('ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n'
                            'property float y\nproperty float z\nend_header\n1.0 2.0 3.0\n')
        if mesh_generated:
            unadjusted = work / occupancy.MAP_MESH
            copyfile(adjusted, unadjusted)
            adjusted.write_text(adjusted.read_text().replace('1.0 2.0 3.0', '0.0 0.0 0.0'))

    monkeypatch.setattr(app.state.jobs, 'start', start)
    client = TestClient(app)
    route = '/api/maps/track/dense-pointcloud'
    assert client.get(route).json() == {'ready': True, 'cloud': None, 'available_distances_m': []}
    assert client.post(route, json={'revision': 2}).status_code == 400
    assert client.post(route, json={'revision': 1, 'integration_distance_m': 0}).status_code == 422
    assert client.get(route, params={'integration_distance_m': 'nan'}).status_code == 422
    assert client.post(route, json={'revision': 1}).json() == {'id': 'dense-job'}
    action, payload, resources = calls[0]
    assert action == 'dense_pointcloud' and {'map:track', 'offline-mapping', 'ros-domain:93'} == set(resources)
    logs = []
    task = SimpleNamespace(check=lambda: None, log=logs.append, run=reconstruct)

    if mesh_generated:
        assert worker.execute(store, task, action, payload) == {'map': 'track', 'point_count': 1}
        meta = client.get(route).json()['cloud']
        assert (meta['frame'], meta['units'], meta['voxel_size_m'], meta['point_count']) == ('map', 'm', 0.05, 1)
        np.testing.assert_array_equal(read_xyz_pcd(folder / occupancy.DENSE_DIRECTORY / occupancy.PCD), [[1, 2, 3]])
        download = client.get(route + '/file')
        assert download.headers['content-disposition'] == 'attachment; filename="pointcloud_map.pcd"'
        assert download.content.endswith(struct.pack('<fff', 1, 2, 3))
        assert client.post(route, json={'revision': 1}).status_code == 400
        # Another range has a different directory and can be generated for the same map.
        selection = {'integration_distance_m': 8}
        assert client.get(route, params=selection).json()['ready']
        assert client.post(route, json={'revision': 1, **selection}).json() == {'id': 'dense-job'}
        _, variant, _ = calls[-1]
        assert variant['integration_distance_m'] == 8.
        assert worker.execute(store, task, action, variant) == {'map': 'track', 'point_count': 1}
        current = client.get(route, params=selection).json()
        assert current['cloud']['integration_distance_m'] == 8.
        assert current['available_distances_m'] == [4., 8.]
        assert client.get(route + '/file', params=selection).content == download.content
        assert client.get(route).json()['cloud']['integration_distance_m'] == 4.
        assert client.post(route, json={'revision': 1, **selection}).status_code == 400
    else:
        with pytest.raises(ValueError, match='地面合わせ前メッシュ'):
            worker.execute(store, task, action, payload)
        assert client.get(route + '/file').status_code == 404

    assert '3Dメッシュを再構築します' in logs[0]
    assert stale.read_text() == 'stale mesh'
    assert (overlay / occupancy.IMAGE).read_bytes() == b'existing grid'
    assert store.load_map('track')['revision'] == 1
    assert not list(store.maps_root.glob('.dense_pointcloud-*'))
