"""校正の実際の時系列形式から候補、採用、Raceline の速度割り当てまでを通す。"""
import csv
import math
import os
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from atd_api.main import create_app
from atd_api.store import atomic_json


@pytest.fixture
def api(tmp_path, monkeypatch):
    repo = Path(__file__).resolve().parents[4]
    monkeypatch.syspath_prepend(str(repo / 'ros2_ws/src/atd_vehicle_calibration'))
    from atd_vehicle_calibration.analysis import analyze

    app = create_app(tmp_path / 'record', tmp_path / 'results')
    store = app.state.store
    run = store.result_root / 'runs/vehicle_calibration/trial'
    run.mkdir(parents=True)
    # Two repetitions of straight plateaus, acceleration/deceleration, and turns.
    states = [(1100, 0.7, 0., 0.), (1250, 1.2, 0., 0.), (1400, 1.7, 0., 0.),
              (1500, .55, .6, 0.), (1000, 1.65, -.5, 0.),
              (1120, .8, 0., .64), (1120, .8, 0., -.72)]
    pico, motion = [], []
    for episode, (throttle, initial_speed, accel, yaw) in enumerate(states * 3):
        for sample in range(41):
            t = sample * .05
            stamp = 100. + 3 * episode + t
            steering = 992 if yaw == 0 else 700 if yaw < 0 else 1250
            pico.append(dict(stamp=stamp, segment=0, instance_id='test', serial='pico', steering_raw=steering,
                             throttle_raw=throttle, rc_valid=True, manual_valid=True, active_path=1))
            motion.append(dict(stamp=stamp, segment=0, velocity_body=[initial_speed + accel*t, 0., 0.],
                               acceleration_body=[accel, 0., 0.], yaw_rate_rps=yaw))
    rows, analysis = analyze(dict(pico=pico, imu=[]), dict(samples=motion))
    with (run / 'timeseries.csv').open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    atomic_json(run / 'summary.json', dict(schema_version=1, source=dict(bag=str(store.record_root / 'day/test'),
                pose_frame='base_link', metadata_sha256='a' * 64, poses_sha256='b' * 64), analysis=analysis,
                timeseries_samples=len(rows), eligible_samples=sum(row['valid'] for row in rows)))
    (run / 'response.png').write_bytes(b'fixture')
    with TestClient(app) as client:
        yield client


ROOT = '/api/calibration/runs/trial/'
MAP = '/api/maps/course'


def test_kart_table_is_opt_in_reusable_and_keeps_its_measured_speed_range(api):
    from atd_api.planning_replay import _core
    from atd_api.speed_tables import load_table

    assert api.get('/api/speed/tables').json()['items'] == []
    endpoint = '/api/speed/tables/kart-throttle-test'
    adopted = api.post(endpoint)
    assert adopted.status_code == 200, adopted.text
    assert api.post(endpoint).json() == adopted.json()
    summary = adopted.json()['table']
    assert api.get('/api/speed/tables').json()['items'] == [summary]
    doc = load_table(api.app.state.store, summary['proposal_sha256'])
    assert doc['source']['provisional'] is True
    assert len(doc['points']) == 12
    assert doc['points'][0] == dict(speed_mps=1.41, throttle_raw=910)
    assert doc['points'][-1] == dict(speed_mps=4.74, throttle_raw=684)
    table = _core('atd_control', 'speed').FeedforwardTable.from_document(doc)
    assert table.interpolate(1.0) is None and table.forward_raw_bounds(1.0) is None
    assert table.interpolate(3.05) == 828


def test_auto_drive_export_checks_measured_points_and_optional_ff_range(api):
    endpoint = '/api/calibration/auto-drive'
    doc = dict(steering=[dict(angle_deg=12, servo_us=1650), dict(angle_deg=-10, servo_us=1370),
                         dict(angle_deg=0, servo_us=1490)],
               forward_throttle=[dict(ch2_raw=992, esc_us=1500), dict(ch2_raw=900, esc_us=1440)],
               brake_level=.13, brake_hold_s=.45)
    answer = api.post(endpoint, json=doc)
    assert answer.status_code == 200, answer.text
    assert answer.json()['yaml'] == (
        'schema: atd.auto_drive.v1\nsteering:\n'
        '  - {angle_deg: -10.0, servo_us: 1370}\n'
        '  - {angle_deg: 0.0, servo_us: 1490}\n'
        '  - {angle_deg: 12.0, servo_us: 1650}\n'
        'forward_throttle:\n'
        '  - {ch2_raw: 900, esc_us: 1440}\n'
        '  - {ch2_raw: 992, esc_us: 1500}\n'
        'brake_level: 0.13\nbrake_hold_s: 0.45\n')
    minimum = dict(reference_forward_us=1000, start_min=.032, sustain_min=.032)
    text = api.post(endpoint, json=doc | dict(throttle=minimum)).json()['yaml']
    assert 'throttle:\n  reference_forward_us: 1000\n  start_min: 0.032\n  sustain_min: 0.032' in text
    parsed = api.post('/api/calibration/read-auto-drive', json=dict(yaml_text=text)).json()
    assert parsed['throttle'] == minimum
    assert api.post(endpoint, json=parsed).json()['yaml'] == text
    for change in (dict(reference_forward_us=1500), dict(start_min=.033), dict(sustain_min=.034)):
        assert api.post(endpoint, json=doc | dict(throttle=minimum | change)).status_code == 400
    assert api.post(endpoint, json=doc | dict(brake_hold_s=0)).status_code == 400
    assert api.post(endpoint, json=doc | dict(brake_level=None)).status_code == 422
    table = api.post('/api/speed/tables/kart-throttle-test').json()['table']['proposal_sha256']
    checked = doc | dict(proposal_sha256=table, max_speed_mps=1.5)
    answer = api.post(endpoint, json=checked)
    assert answer.status_code == 200, answer.text
    assert api.post(endpoint, json=checked | dict(max_speed_mps=1.)).status_code == 400
    full = checked | dict(forward_throttle=[dict(ch2_raw=992, esc_us=1500), dict(ch2_raw=684, esc_us=1300)])
    assert api.post(endpoint, json=full | dict(max_speed_mps=4.74)).status_code == 200
    outside_table = api.post(endpoint, json=full | dict(max_speed_mps=10.))
    assert outside_table.status_code == 400 and 'FF 表の速度域' in outside_table.json()['detail']
    outside_limit = api.post(endpoint, json=full | dict(max_speed_mps=10.01))
    assert outside_limit.status_code == 400 and '10 m/s 以下' in outside_limit.json()['detail']
    short = [*doc['forward_throttle'][:1], dict(ch2_raw=920, esc_us=1450)]
    answer = api.post(endpoint, json=checked | dict(forward_throttle=short))
    assert answer.status_code == 400 and 'カバーしていません' in answer.json()['detail']


def test_actuator_candidates_are_read_from_the_selected_analysis_without_changing_ff(api):
    path = api.app.state.store.result_root / 'runs/vehicle_calibration/trial/summary.json'
    from atd_api.store import read_json
    original_ff = api.get(ROOT + 'candidates').json()['proposal_sha256']
    url = ROOT + 'actuator-candidates'
    assert api.get(url).json()['status'] == 'missing_pwm'
    summary = read_json(path)
    del summary['analysis']['actuator_candidates']
    atomic_json(path, summary)
    assert api.get(url).json()['status'] == 'older_report'
    points = dict(status='available', wheelbase_m=.25, steering=[dict(angle_deg=0., servo_us=1490, samples=18)],
                  forward_throttle=[dict(ch2_raw=992, esc_us=1500, samples=12)])
    summary['analysis']['actuator_candidates'] = points
    atomic_json(path, summary)
    assert api.get(url).json() == dict(points, run_id='trial', bag='day/test')
    assert api.get(ROOT + 'candidates').json()['proposal_sha256'] == original_ff


def test_reviewed_speed_table_is_reusable_and_bound_to_its_source(api, monkeypatch):
    import json
    from atd_api import jetson_bridge, live_input
    from atd_api.speed_tables import TABLES
    from atd_api.store import read_json
    digest = api.get(ROOT + 'candidates').json()['proposal_sha256']
    selection = dict(run_id='trial', proposal_sha256=digest)
    assert api.post('/api/speed/tables', json=dict(selection, proposal_sha256='f'*64)).status_code == 400
    adopted = api.post('/api/speed/tables', json=selection)
    assert adopted.status_code == 200, adopted.text
    assert api.post('/api/speed/tables', json=selection).json() == adopted.json()
    assert api.get('/api/speed/tables').json()['items'] == [adopted.json()['table']]
    sent = []

    def send(connection, path, method, body):
        sent.append((path, method, body))
        return dict(saved=True, proposal_sha256=body['table']['proposal_sha256'], run_id=body['table']['run_id'])

    monkeypatch.setattr(live_input, 'bridge_request', send)
    selected = dict(instance_id='jetson-a', proposal_sha256=digest)
    reply = api.put('/api/live/speed-table', json=selected)
    assert reply.status_code == 200 and reply.json()['proposal_sha256'] == digest
    route, method, body = sent.pop()
    assert (route, method) == ('/live/speed-table', 'PUT') and repr(route) in jetson_bridge.REMOTE
    assert body['instance_id'] == selected['instance_id']
    assert body['table']['points'] == [{k: point[k] for k in ('speed_mps', 'throttle_raw')}
                                       for point in api.get(ROOT + 'feedforward.json',
                                                            params={'proposal_sha256': digest}).json()['points']]
    path = api.app.state.store.result_root / TABLES / (digest + '.json')
    saved = read_json(path)
    saved['table']['points'][0]['throttle_raw'] += 1
    path.write_text(json.dumps(saved))
    assert api.put('/api/live/speed-table', json=selected).status_code == 400
    assert not sent
    listing = api.get('/api/speed/tables').json()
    assert not listing['items'] and listing['issues']


def adopt(api, fields):
    proposal = api.get(ROOT + 'candidates')
    assert proposal.status_code == 200, proposal.text
    data = proposal.json()
    revision = api.get(MAP).json()['revision']
    request = dict(revision=revision, run_id='trial', proposal_sha256=data['proposal_sha256'], fields=fields)
    result = api.post(MAP + '/raceline-calibration', json=request)
    assert result.status_code == 200, result.text
    return data, result.json(), request


def test_review_export_and_select_against_original_report(api):
    api.post('/api/maps', json={'id': 'course'})
    data, doc, request = adopt(api, ['accel', 'decel'])
    assert doc['raceline_calibration']['limits'] == {key: data['limits'][key]['value'] for key in request['fields']}
    assert data['bag'] == 'day/test'
    download = api.get(ROOT + 'feedforward.json', params={'proposal_sha256': data['proposal_sha256']})
    assert download.status_code == 200 and 'attachment' in download.headers['content-disposition']
    table = download.json()
    assert table['schema'] == 'atd.throttle_feedforward.v1' and table['output_unit'] == 'sbus_raw_ch2'
    assert [(point['speed_mps'], point['throttle_raw']) for point in table['points']] == [
        (.7, 1100), (1.2, 1250), (1.7, 1400)]

    path = api.app.state.store.result_root / 'runs/vehicle_calibration/trial/timeseries.csv'
    with path.open('a') as stream:
        stream.write('\n')
    # Even changes that leave the numerical result intact require a fresh review.
    rejected = api.post(MAP + '/raceline-calibration', json=dict(request, revision=doc['revision']))
    assert rejected.status_code == 400 and '再読込' in rejected.json()['detail']
    assert api.get(MAP).json() == doc
    assert api.get(ROOT + 'feedforward.json', params={'proposal_sha256': data['proposal_sha256']}).status_code == 400


def test_real_raceline_uses_reviewed_limits(api, monkeypatch):
    python = os.getenv('ATD_TEST_RACELINE_PYTHON')
    if not python:
        pytest.skip('実 QP helper は ATD_TEST_RACELINE_PYTHON 指定時に確認')
    monkeypatch.setenv('ATD_RACELINE_PYTHON', python)
    document = api.post('/api/maps', json={'id': 'course'}).json()

    def ring(radius):
        return [[radius * math.cos(i * math.tau / 36), radius * math.sin(i * math.tau / 36)] for i in range(36)]

    saved = api.put(MAP, json=dict(document, left=ring(3.), right=ring(5.)))
    assert saved.status_code == 200, saved.text
    data, doc, _ = adopt(api, ['curvature_limit', 'lateral_accel', 'accel', 'decel'])
    expected = {key: candidate['value'] for key, candidate in data['limits'].items()}
    for kind in ['centerline', 'raceline']:
        request = dict(revision=doc['revision'], kind=kind, settings=dict(max_speed=4.))
        start = api.post(MAP + '/generate', json=request)
        assert start.status_code == 200, start.text
        job_id = start.json()['id']
        api.app.state.jobs.children[job_id].wait(timeout=60)
        state = api.get('/api/jobs/' + job_id).json()
        assert state['status'] == 'succeeded', api.get(f'/api/jobs/{job_id}/log').text
        doc = api.get(MAP).json()
    line = doc['lines']['raceline']
    assert all(line['settings'][key] == value for key, value in expected.items())
    for _, _, _, _, curvature, speed, acceleration in line['profile']:
        assert abs(curvature) <= expected['curvature_limit'] * 1.01
        assert speed**2 * abs(curvature) <= expected['lateral_accel'] + 1e-8
        assert -expected['decel'] - 1e-8 <= acceleration <= expected['accel'] + 1e-8


def test_normalized_table_keeps_source_and_uses_recorded_endpoints(api):
    base = '/api/speed/tables'
    src = api.post(base + '/kart-throttle-test').json()['table']['proposal_sha256']
    curve = [dict(ch2_raw=992, esc_us=1500), dict(ch2_raw=684, esc_us=1300)]
    request = dict(proposal_sha256=src, forward_throttle=curve, forward_us=1100)
    response = api.post(base + '/normalize', json=request)
    assert response.status_code == 200, response.text
    key = response.json()['table']['proposal_sha256']
    assert key != src and api.post(base + '/normalize', json=request).json() == response.json()
    assert api.get(base + '/' + src).json()['output_unit'] == 'sbus_raw_ch2'
    document = api.get(base + '/' + key).json()
    assert document['output_unit'] == 'normalized_throttle'
    assert document['normalization']['source_proposal_sha256'] == src
    assert document['points'][-1]['throttle'] == .5
    for bad in (dict(forward_us=1350), dict(proposal_sha256=key),
                dict(forward_throttle=[curve[0], dict(ch2_raw=700, esc_us=1300)])):
        assert api.post(base + '/normalize', json=request | bad).status_code == 400
    settings = dict(steering=[dict(angle_deg=-12, servo_us=1850), dict(angle_deg=0, servo_us=1516),
                              dict(angle_deg=10, servo_us=1250)],
                    throttle=dict(reference_forward_us=1100, start_min=.04, sustain_min=.038),
                    brake_level=.1, brake_hold_s=.2, proposal_sha256=key, max_speed_mps=1.5)
    result = api.post('/api/calibration/auto-drive', json=settings)
    assert result.status_code == 200 and 'forward_throttle' not in result.json()['yaml']
    imported = api.post('/api/calibration/read-auto-drive', json=dict(yaml_text=result.json()['yaml']))
    assert imported.json()['throttle'] == settings['throttle']
    assert api.post('/api/calibration/auto-drive', json=settings | dict(proposal_sha256=src)).status_code == 400


def test_yaml_import_and_checked_drive_file_deployment(api):
    from unittest.mock import patch
    from atd_api.jetson_bridge import REMOTE

    assert "'/vehicle/drive-files'" in REMOTE
    key = api.post('/api/speed/tables/kart-throttle-test').json()['table']['proposal_sha256']
    doc = dict(steering=[dict(angle_deg=-15, servo_us=1800), dict(angle_deg=0, servo_us=1516),
                         dict(angle_deg=15, servo_us=1200)],
               forward_throttle=[dict(ch2_raw=684, esc_us=1300), dict(ch2_raw=992, esc_us=1500)],
               throttle=dict(reference_forward_us=1000, start_min=.032, sustain_min=.032),
               brake_level=.5, brake_hold_s=.35)
    endpoint = '/api/calibration/auto-drive'
    default = api.post(endpoint, json=doc | dict(proposal_sha256=key))
    assert default.status_code == 400 and '速度上限 5 m/s' in default.json()['detail']
    text = api.post(endpoint, json=doc | dict(proposal_sha256=key, max_speed_mps=1.5)).json()['yaml']
    load = '/api/calibration/read-auto-drive'
    assert api.post(load, json=dict(yaml_text=text)).json() == doc
    for invalid in ('[]', '!!invalid_tag', 'schema: 1', text + 'unknown: 1', text + 'brake_level: 1'):
        assert api.post(load, json=dict(yaml_text=invalid)).status_code == 400
    payload = dict(yaml_text=text, instance_id='jetson', proposal_sha256=key, revision='b'*64, max_speed_mps=1.5)
    target = '/api/vehicle/drive-files'
    with patch('atd_api.live_input.bridge_request') as bridge:
        bridge.return_value = dict(saved=True, proposal_sha256=key, identity=dict(instance_id='jetson'))
        with patch.object(api.app.state.store, 'connection', return_value={}):
            assert api.post(target, json=payload | dict(yaml_text=text + '# edited')).status_code == 400
            assert api.post(target, json=payload | dict(max_speed_mps=6)).status_code == 400
            bridge.assert_not_called()
            assert api.post(target, json=payload).status_code == 200
            sent = bridge.call_args.args[-1]
            assert sent['yaml'] == text and sent['table']['proposal_sha256'] == key
            bridge.return_value['identity']['instance_id'] = 'other'
            assert api.post(target, json=payload).status_code == 400
