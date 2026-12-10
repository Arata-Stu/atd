"""実際の API・worker・成果物配信を通し、外部の ROS コマンドだけを置き換える。"""
from hashlib import sha256
import os

import pytest
from fastapi.testclient import TestClient

from atd_api.main import create_app
from atd_api.store import atomic_json


@pytest.mark.parametrize('source_kind', ['archive', 'unsupported', 'legacy-map'])
def test_calibration_job_publishes_diagnostics_after_reopening(tmp_path, monkeypatch, source_kind):
    record, results = tmp_path / 'record', tmp_path / 'results'
    bag = record / 'rosbags/day1/short'
    bag.mkdir(parents=True)
    metadata = b'test metadata'
    (bag / 'metadata.yaml').write_bytes(metadata)
    if source_kind == 'legacy-map':
        source = dict(kind='nvidia_offline', bag='day1/short', metadata_sha256=sha256(metadata).hexdigest(),
                      inputs=dict(base_frame='base_link'))
        folder = results / 'maps/test-map'
        atomic_json(folder / 'mapping.json', dict(source=source))
        poses = folder / 'nvidia/poses/odom_poses.tum'
        poses.parent.mkdir(parents=True)
        poses.write_text('1 0 0 0 0 0 0 1\n')
        report = results / 'runs/vehicle_calibration/legacy-report'
        atomic_json(report / 'summary.json', dict(schema_version=1, source=dict(source, bag=str(bag)),
                    analysis={}, eligible_samples=0, timeseries_samples=1))
        (report / 'timeseries.csv').write_text('time\n1\n')
        (report / 'response.png').write_bytes(b'legacy plot')

    # Use the regular worker subprocess, without sourcing a host ROS installation.
    commands = tmp_path / 'bin'
    commands.mkdir()
    shell = commands / 'bash'
    shell.write_text('#!/bin/sh\n[ "$3" = atd-ros-worker ] || exit 99\nshift 3\nexec "$@"\n')
    shell.chmod(0o755)
    ros = commands / 'ros2'
    ros.write_text('''#!/usr/bin/env python3
from hashlib import sha256
from pathlib import Path
import json
import os
import sys

args = sys.argv[1:]
def arg(name):
    return args[args.index(name) + 1]
if args[:3] == ['run', 'atd_vehicle_calibration', 'generate_vo']:
    assert args[3] == '--vo-only'
    assert Path(arg('--camera-config')).is_file() and arg('--base-frame') == 'base_link'
    if os.environ.get('ATD_TEST_VO_UNSUPPORTED') == '1':
        sys.exit(4)
    poses = Path(arg('--output')) / 'poses'
    poses.mkdir()
    (poses / 'odom_poses.tum').write_text('1 0 0 0 0 0 0 1\\n')
    (poses.parent / 'odometry_options.json').write_text(json.dumps({'ground_constraint': True, 'slam': False}))
    (poses.parent / 'timings.json').write_text(json.dumps([
        {'label': 'ステレオ画像の抽出', 'seconds': 0.02},
        {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': 0.03},
        {'label': 'VO 軌跡の平面拘束', 'seconds': 0.01},
    ]))
    sys.exit(0)
if args[:3] == ['run', 'isaac_mapping_ros', 'create_map_offline.py']:
    raise AssertionError('Calibration VO must not fall back to map generation')
if args[:2] != ['run', 'atd_vehicle_calibration']:
    sys.exit(99)
if args[2] == 'check_bag' or args == ['run', 'atd_vehicle_calibration', 'analyze', '--help']:
    sys.exit(0)
output, bag = Path(arg('--output')), Path(arg('--bag'))
output.mkdir()
source = dict(bag=str(bag), poses=arg('--poses'), pose_frame=arg('--pose-frame'),
              metadata_sha256=sha256((bag / 'metadata.yaml').read_bytes()).hexdigest(),
              poses_sha256=sha256(Path(arg('--poses')).read_bytes()).hexdigest())
summary = dict(schema_version=1, source=source, analysis={}, eligible_samples=0, timeseries_samples=8)
(output / 'summary.json').write_text(json.dumps(summary))
(output / 'timeseries.csv').write_text('stamp,valid\\n1,false\\n')
(output / 'response.png').write_bytes(b'test png body')
sys.exit(2)
''')
    ros.chmod(0o755)
    monkeypatch.setenv('PATH', str(commands) + os.pathsep + os.environ['PATH'])
    monkeypatch.setenv('ATD_TEST_VO_UNSUPPORTED', '1' if source_kind == 'unsupported' else '0')
    with TestClient(create_app(record, results)) as api:
        options = api.get('/api/calibration/options', params={'bag': 'day1/short'})
        assert options.status_code == 200
        assert options.json()['poses'] == []
        request = {'bag': 'day1/short'}
        assert api.post('/api/calibration/runs', json={**request, 'map_id': 'same', 'pose_id': 'same'}).status_code == 400
        if source_kind == 'legacy-map':
            rejected = api.post('/api/calibration/runs', json={**request, 'map_id': 'test-map'})
            assert rejected.status_code == 400 and '再生成' in rejected.text
            assert api.get('/api/calibration/runs/legacy-report/response.png').content == b'legacy plot'
        started = api.post('/api/calibration/runs', json=request)
        assert started.status_code == 200, started.text
        job_id = started.json()['id']
        api.app.state.jobs.children[job_id].wait(timeout=20)

    with TestClient(create_app(record, results)) as reopened:
        state = reopened.get('/api/jobs/' + job_id).json()
        if source_kind == 'unsupported':
            assert state['status'] == 'failed'
            assert '終了コード 4' in reopened.get(f'/api/jobs/{job_id}/log').text
            assert not list((results / 'runs/vehicle_calibration_vo').iterdir())
            assert not list((results / 'maps').iterdir())
            return
        assert state['status'] == 'succeeded', reopened.get(f'/api/jobs/{job_id}/log').text
        assert state['finished'] >= state['started'] and state['elapsed_seconds'] > 0
        entry = next(row for row in reopened.get('/api/jobs/history').json()['items'] if row['id'] == job_id)
        assert entry['elapsed_seconds'] == state['elapsed_seconds']
        assert entry['timings'] == state['timings']
        extraction_index = next(index for index, row in enumerate(state['timings'])
                                if row['label'] == 'ステレオ画像の抽出')
        assert state['timings'][extraction_index:extraction_index + 3] == [
            {'label': 'ステレオ画像の抽出', 'seconds': 0.02},
            {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': 0.03},
            {'label': 'VO 軌跡の平面拘束', 'seconds': 0.01},
        ]
        assert state['result']['outcome'] == 'no_eligible_samples'
        assert state['result']['pose_reused'] is False
        key = state['result']['pose_id']
        pose_sources = reopened.get('/api/calibration/options', params={'bag': 'day1/short'}).json()['poses']
        assert [item['pose_id'] for item in pose_sources] == [key]
        assert 'map_id' not in state['result']
        assert (results / 'runs/vehicle_calibration_vo' / key / 'mapping.json').is_file()
        assert not (results / 'maps' / key).exists()
        report = reopened.get('/api/calibration/options').json()['runs'][0]
        assert report['id'] == state['result']['run_id'] and report['bag'] == 'day1/short'
        root = '/api/calibration/runs/' + report['id'] + '/'
        assert reopened.get(root + 'response.png').headers['content-type'] == 'image/png'
        table = reopened.get(root + 'timeseries.csv')
        assert table.text.startswith('stamp,valid') and 'attachment' in table.headers['content-disposition']
        summary = reopened.get(root + 'summary.json').json()
        assert summary['eligible_samples'] == 0
        assert summary['source']['pose_frame'] == 'base_link'
        assert reopened.get(root + 'metadata.yaml').status_code == 400
