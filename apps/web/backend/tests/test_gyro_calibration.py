import json
from pathlib import Path
from types import SimpleNamespace

from fastapi.testclient import TestClient
import numpy as np
import pytest

from atd_api import gyro_calibration as gyro, jetson_bridge
from atd_api.main import create_app
from atd_processing.gyro_bag import gyro_topic, RAW, IMU
from atd_processing.gyro_calibration import combine, measure, NS, samples

ROOT = '/api/camera-calibration/gyro/'
T = 1797408037566373535


def series():
    rows = [[str(T + i*5_000_000), .002, .004 + .001*(i % 2), .001] for i in range(800)]
    return dict(samples=rows, frame='camera_gyro_optical_frame', topic=RAW, serial='A', session='one',
                temperatures=[[str(T), 30.], [str(T+NS), 32.]],
                rotation=[[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


@pytest.fixture
def client(tmp_path):
    app = create_app(tmp_path/'record', tmp_path/'result')
    with TestClient(app) as c:
        yield c


def test_window_boundaries_and_pooled_sample_deviation():
    data = series()
    del data['samples'][20:22]
    data['samples'][430][1] = .08
    windows = measure(data, T, 4)['windows']
    assert [w['count'] for w in windows] == [198, 200, 200, 200]
    assert windows[0]['asic_c'] == 30 and windows[1]['asic_c'] == 32
    assert windows[2]['issues'] and windows[3]['asic_c'] is None
    assert windows[0]['first_ns'] == str(T) and windows[1]['first_ns'] == str(T+NS)
    merged = combine([windows[i] for i in (0, 1, 3)])
    assert not merged['issues'] and merged['max_gap_ms'] == 15.
    actual = np.array([[z,-x,-y] for t,x,y,z in data['samples'] if (int(t)-T)//NS != 2])
    np.testing.assert_allclose(merged['mean'], actual.mean(axis=0))
    np.testing.assert_allclose(merged['sd'], actual.std(axis=0, ddof=1), atol=1e-14)


def test_boundaries_gaps_and_drift_block_selection():
    data = series()
    del data['samples'][196:204]
    for row in data['samples'][-200:]:
        row[2] += .002
    windows = measure(data, T, 4)['windows']
    assert all(not w['issues'] for w in windows)
    assert combine(windows[:2])['issues'] == ['区間の境界に欠測があります']
    assert '安定' in combine(windows[-2:])['issues'][0]
    assert measure(data, T+4*NS, 1)['windows'][0]['count'] == 0
    data['samples'][0][1] = float('nan')
    with pytest.raises(ValueError):
        samples(data)
    with pytest.raises(ValueError):
        samples(dict(series(), rotation=np.diag([1.,1.,-1.])))
    with pytest.raises(ValueError):
        samples(dict(series(), samples=series()['samples'][::-1]))


def test_topic_selection_uses_only_recorded_imu():
    def entry(name, count, kind='sensor_msgs/msg/Imu'):
        return dict(topic_metadata=dict(name=name, type=kind), message_count=count)
    tf = entry('/tf_static',1,'tf2_msgs/msg/TFMessage')
    meta = dict(topics_with_message_count=[tf,entry(IMU,1),entry(RAW,0)])
    assert gyro_topic(meta) == IMU
    meta['topics_with_message_count'][-1]['message_count'] = 1
    assert gyro_topic(meta) == RAW
    with pytest.raises(ValueError):
        gyro_topic(dict(topics_with_message_count=[tf]))
    with pytest.raises(ValueError):
        gyro_topic(dict(topics_with_message_count=[entry(RAW,1)]))


def test_live_rejects_changed_source_and_ignores_previous_samples(client, monkeypatch):
    data = series()
    rows = data['samples']
    rows[0][1] = 1.
    data['samples'] = rows[:201]
    response = dict(window=data, identity=dict(instance_id='device'))
    monkeypatch.setattr(gyro, 'call', lambda *_: response)
    url = ROOT+'live'
    state = client.get(url).json()
    payload = dict(session=state['session'], start_ns=state['latest_ns'], seconds=1)
    assert client.post(url,json=payload).status_code == 400
    data['samples'] = rows
    response['identity']['instance_id'] = 'changed'
    assert client.post(url,json=payload).status_code == 400
    response['identity']['instance_id'] = 'device'
    assert client.post(url,json=dict(payload,start_ns=str(T-1))).status_code == 400
    result = client.post(url,json=payload).json()
    assert result['source']=='Live' and result['windows'][0]['first_ns']==rows[201][0]
    assert result['stats']['count']==200 and not result['stats']['issues']
    np.testing.assert_allclose(result['stats']['mean'], [.001,-.002,-.0045])
    response['window'] = None
    assert client.get(url).json()['session'] is None
    assert client.post(url,json=payload).status_code == 400


def test_guarded_save_restore_and_reselection(client):
    store = client.app.state.store
    data = series()
    data['samples'][432][1] = .2
    key = gyro.keep(store, data, T, 3, 'test/bag')['measurement_id']
    body = dict(measurement_id=key, indices=[0,1], save=True, stationary=True)
    for edit in (dict(indices=[-1]),dict(indices=[1,1]),dict(indices=[2]),dict(indices=[3]),dict(stationary=False)):
        assert client.post(ROOT+'fit', json=dict(body,**edit)).status_code == 400
    assert client.post(ROOT+'fit', json=dict(body, mean=[0,0,0])).status_code == 422
    assert client.post(ROOT+'fit', json=dict(body,save=False)).status_code == 200
    assert client.get(ROOT+'results').json() == []
    result = client.post(ROOT+'fit', json=body).json()
    assert client.get(ROOT+'results').json()==[result['summary']]
    gyro.storage(store,key).unlink()
    doc = client.get(ROOT+'results/'+result['summary']['id']).json()
    assert doc['bias_rad_s']==pytest.approx(-.0045)
    assert doc['measurement']==client.get(ROOT+'measurements/'+key).json()
    assert client.post(ROOT+'fit', json=dict(body,indices=[1])).json()['stats']['count']==200
    assert len(client.get(ROOT+'results').json())==2
    assert client.get('/api/camera-calibration/results').json()==[]


def test_bag_job_rechecks_recording(client, monkeypatch):
    app = client.app
    folder = app.state.store.record_root/'test'
    folder.mkdir()
    meta = folder/'metadata.yaml'
    meta.write_text('input')
    monkeypatch.setattr(app.state.jobs, 'start', lambda action,payload,*args: dict(action=action,payload=payload))
    job=client.post(ROOT+'bag',json=dict(bag='test',edge='end',offset_s=2.,seconds=3)).json()
    assert job['action']=='gyro_extract'
    def run(argv, ros):
        assert ros and argv[-4:-1]==['end','2.0','3']
        Path(argv[-1]).write_text(json.dumps(dict(series(),start_ns=str(T),
            first_gyro_ns=str(T),last_gyro_ns=str(T+4*NS))))
    task=SimpleNamespace(run=run,check=lambda: None)
    key=gyro.extract(app.state.store,task,job['payload'])['measurement_id']
    assert client.get(ROOT+'measurements/'+key).json()['stats']['count']==600
    meta.write_text('changed')
    with pytest.raises(ValueError,match='変更'):
        gyro.extract(app.state.store,task,job['payload'])


def test_jetson_status_uses_gyro_channel_only(monkeypatch):
    monkeypatch.setattr(jetson_bridge._gyro,'read',lambda cmd,port,nonce: {'ok':True})
    assert jetson_bridge.request(dict(host='test',user='atd'),'/camera/gyro')=={'ok':True}
