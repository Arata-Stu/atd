import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from atd_api import gyro_calibration, gyro_mapping, offline
from atd_api.main import create_app
from atd_api.store import atomic_json
from atd_processing.gyro_bag import IMU

T = 1797408037566373535
BUILD = '/api/maps/build'
REQUEST = dict(id='test', bag='recorded')


def sample(rate=.004):
    return dict(topic=IMU, serial='D455', start_ns=str(T), frame='camera_gyro_optical_frame',
                samples=[[str(T + i * 2_500_000), 0., rate, 0.] for i in range(400)],
                rotation=[[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]], temperatures=[[str(T), 31.]])


@pytest.fixture
def client(tmp_path, monkeypatch):
    app = create_app(tmp_path / 'record', tmp_path / 'result')
    bag = app.state.store.record_root / 'recorded'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('record')
    exe = tmp_path / 'planar_vo_bag'
    exe.touch(mode=0o700)
    monkeypatch.setattr(gyro_mapping, 'BIN', exe)
    monkeypatch.setattr(offline.shutil, 'which', lambda name: '/usr/bin/ros2')
    monkeypatch.setattr(app.state.jobs, 'start', Mock(return_value={'id': 'started'}))
    with TestClient(app) as c:
        yield c


def save_live(client):
    doc = gyro_calibration.keep(client.app.state.store, sample(.003), T, 1, 'Live', session='active')
    response = client.post('/api/camera-calibration/gyro/fit', json=dict(
        measurement_id=doc['measurement_id'], indices=[0], stationary=True, save=True))
    return response.json()['summary']['id']


@pytest.mark.parametrize('choice', [{}, {'stationary_start': False}, {'calibration_id': 'absent'},
                                    {'calibration_id': 'absent', 'stationary_start': True},
                                    {'stationary_start': 1}, {'bias_rad_s': 0.}])
def test_requires_one_confirmed_source(client, choice):
    response = client.post(BUILD, json=dict(REQUEST, gyro_z=choice))
    assert response.status_code in (400, 422)
    client.app.state.jobs.start.assert_not_called()


def test_visual_stays_compatible_and_accepts_custom_inputs(client):
    request = dict(REQUEST, left_frame='left')
    assert client.post(BUILD, json=dict(request, gyro_z=dict(stationary_start=True))).status_code == 400
    gyro_mapping.BIN.unlink()
    assert client.post(BUILD, json=dict(REQUEST, gyro_z=dict(stationary_start=True))).status_code == 400
    assert client.post(BUILD, json=request).is_success
    payload = client.app.state.jobs.start.call_args.args[1]
    assert payload['left_frame'] == 'left' and 'gyro_z' not in payload


@pytest.mark.parametrize('saved', [True, False])
def test_single_pass_map_with_calibrated_body_z(client, saved):
    key = save_live(client) if saved else None
    choice = dict(calibration_id=key) if saved else dict(stationary_start=True)
    assert client.post(BUILD, json=dict(REQUEST, gyro_z=choice)).is_success
    action, payload, resources, _ = client.app.state.jobs.start.call_args.args
    assert action == 'map_build' and 'record:recorded' in resources
    store = client.app.state.store
    commands = []

    def run(command, *, ros):
        assert ros
        commands.append(command)
        if command[1].endswith('gyro_bag.py'):
            atomic_json(Path(command[-1]), sample(.2 if saved else .004))
        elif command[0] == str(gyro_mapping.BIN):
            flags = dict(zip(command[1::2], command[2::2], strict=True))
            assert flags['--gyro-topic'] == IMU and flags['--gyro-axes'] == 'z'
            assert flags['--mode'] == 'gyro' and flags['--dof'] == '6'
            assert flags['--ground-constraint'] == flags['--save-frames'] == 'true'
            assert flags['--slam'] == 'planar'
            assert float(flags['--bias-rad-s']) == pytest.approx(-.003 if saved else -.004)
            path = Path(flags['--output'])
            path.write_text('status,gyro_used\ninitializing,0\nok,1\nok,0\n')
            for name in ('poses/odom_poses.tum', 'poses/ground_poses.tum',
                         'poses/keyframe_pose_optimized.tum', 'cuvslam_map/data.mdb'):
                target = path.parent / name
                target.parent.mkdir(exist_ok=True)
                target.write_bytes(b'saved')
        else:
            assert command[1].endswith('landmark_frames.py')
            atomic_json(Path(command[2]) / 'map_frames/rectified/frames_meta.json', {})

    task = SimpleNamespace(run=run, key='abc', log=lambda text: None, check=lambda: None)
    assert offline.map_build(store, task, payload)['cuvslam_ready']
    assert len(commands) == 3
    doc = store.load_map('test')['source']
    assert 'gyro_z' not in doc['inputs']
    assert doc['odom_poses']['frame'] == 'base_link'
    options = doc['mapping_options']
    assert options['estimator'] == 'gyro_z' and options['ground_constraint'] and options['dof'] == 6
    info = options['gyro']
    assert info['calibration_id'] == key and info['calibration_samples'] == 400
    assert info['image_pairs'] == 3 and info['gyro_intervals'] == 1


@pytest.mark.parametrize('change', ['serial', 'frame', 'rotation', 'bias', 'coordinate_frame', 'stationary'])
def test_incompatible_calibration(client, change):
    store = client.app.state.store
    data = sample()
    key = save_live(client)
    path = gyro_calibration.results(store) / (key + '.json')
    doc = json.loads(path.read_text())
    if change == 'serial':
        data['serial'] = 'different'
    if change == 'frame':
        data['frame'] = 'different'
    if change == 'rotation':
        data['rotation'] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    if change == 'bias':
        doc['bias_rad_s'] = 1
    if change == 'coordinate_frame':
        doc['measurement']['coordinate_frame'] = 'camera_link'
    if change == 'stationary':
        doc['stationary'] = False
    atomic_json(path, doc)
    with pytest.raises(ValueError):
        gyro_mapping.bias(store, dict(calibration_id=key), data, 'resource')


def test_motion_blocks_start_calibration(client):
    with pytest.raises(ValueError, match='冒頭'):
        gyro_mapping.bias(client.app.state.store, dict(stationary_start=True), sample(.2), 'resource')


@pytest.mark.parametrize('rows', ['initializing,0\nok,0', 'initializing,0\nok,1\nlost,0', 'initializing,1\nok,1'])
def test_tracking_loss_or_no_gyro_is_not_a_gyro_map(tmp_path, rows):
    path = tmp_path / 'gyro.csv'
    path.write_text('status,gyro_used\n' + rows)
    with pytest.raises(ValueError):
        gyro_mapping._coverage(path)
