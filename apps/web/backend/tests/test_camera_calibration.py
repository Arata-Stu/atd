from copy import deepcopy

from fastapi.testclient import TestClient
import pytest

from atd_api.main import create_app
from atd_api import camera_calibration as cam


@pytest.fixture
def client(tmp_path, monkeypatch):
    app = create_app(tmp_path / 'record', tmp_path / 'results')
    eyes = ['infra1', 'infra2']
    frame = dict(mode='stereo_calib', info={k: dict(size=[640, 480]) for k in eyes},
                 sdk=dict(serial='A', cameras={k: dict(size=[640, 480]) for k in eyes}))
    monkeypatch.setattr(cam, 'call', lambda *_: dict(frame=deepcopy(frame)))
    with TestClient(app) as c:
        yield c, frame


def test_immutable_original_and_recalculation(client, monkeypatch):
    c, frame = client
    url = '/api/camera-calibration/'
    a = c.get(url+'live').json()['frame']
    frame['info']['infra1']['K'] = [1]*9
    b = c.get(url+'live').json()['frame']
    assert a['reference'] == b['first'] != b['reference']
    assert 'K' not in c.get(url+'reference/'+a['reference']).json()['info']['infra1']
    assert b['factory'] is None
    assert c.post(url+'reference/'+a['reference']+'/factory', json={'unchanged': False}).status_code == 422
    assert c.post(url+'reference/'+a['reference']+'/factory', json={'unchanged': True}).status_code == 200
    assert c.post(url+'reference/'+b['reference']+'/factory', json={'unchanged': True}).status_code == 400
    assert c.get(url+'live').json()['frame']['factory'] == a['reference']
    calls = []
    def compute(data):
        calls.append(data)
        return dict(candidate=dict(cameras=data['info']))
    monkeypatch.setattr(cam, 'calculate', compute)
    rows = [dict(stamps={k: str(1000+i) for k in a['info']},
                 points={k: [[x, 3] for x in range(54)] for k in a['info']}) for i in range(12)]
    body = dict(frames=rows, reference=b['reference'], square=25, mode=b['mode'], source='live', save=True)
    result = c.post(url+'fit', json=body)
    assert result.status_code == 200, result.text
    key = result.json()['summary']['id']
    assert len(c.get(url+'results').json()) == 1
    assert c.get(url+'results/'+key).json()['inputs']['frames'] == rows
    assert 'initial' in calls[0]
    assert c.post(url+'fit', json=dict(body, compare=key, save=False)).status_code == 200
    assert calls[-1]['compare']['past'] == result.json()['candidate']
    assert len(c.get(url+'results').json()) == 1
    frame['sdk']['serial'] = 'B'
    other = c.get(url+'live').json()['frame']
    assert other['first'] != a['first']
    assert c.post(url+'fit', json=dict(body, reference=other['reference'], compare=key)).status_code == 400
    rows[-1]['stamps']['infra2'] = '30000000'
    assert c.post(url+'fit', json=body).status_code == 400
    assert c.post(url+'fit', json=dict(body, frames=rows[:11])).status_code == 422
