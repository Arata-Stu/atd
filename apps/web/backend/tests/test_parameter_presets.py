from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from fastapi.testclient import TestClient
import pytest

from atd_api.jetson_bridge import BridgeUnavailable
from atd_api.main import create_app


URL = '/api/live/parameter-presets'
APPLY = '/api/live/parameters?target=jetson'


def test_notebook_saves_selected_values_per_target_across_restart(tmp_path):
    roots = (tmp_path / 'records', tmp_path / 'results')
    client = TestClient(create_app(*roots))
    custom = dict(node='/namespace/atd_sensor', name='低照度', values={'gain': 3.25, 'mode': 'manual', 'mask': [1, 2]})
    with patch('atd_api.live_input.bridge_request') as ssh:
        saved = client.post(URL + '?target=jetson', json=custom).json()
        assert saved == dict(custom, id=saved['id'], target='jetson')
        assert client.post(URL + '?target=jetson', json=custom).status_code == 400
        gazebo = client.post(URL + '?target=gazebo', json=dict(custom, node='/atd_gazebo_control',
                                                               values={'speed_kp': 3.25})).json()
        assert gazebo['id'] != saved['id']
        reopened = TestClient(create_app(*roots))
        assert reopened.get(URL + '?target=jetson').json() == {'items': [saved]}
        delete = URL + '/' + saved['id']
        assert reopened.delete(delete + '?target=gazebo').status_code == 404
        assert reopened.delete(delete + '?target=jetson').json() == {'deleted': True}
        assert reopened.get(URL + '?target=gazebo').json() == {'items': [gazebo]}
        assert reopened.get(URL + '?target=jetson').json() == {'items': []}
        ssh.assert_not_called()


def test_concurrent_preset_creation_keeps_both_clients_changes(tmp_path):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    url = URL + '?target=jetson'
    def add(i):
        return client.post(url, json=dict(name=str(i), node='/atd_tune', values={'gain': i})).status_code
    with ThreadPoolExecutor(4) as workers:
        assert list(workers.map(add, range(8))) == [200] * 8
    assert {row['name'] for row in client.get(url).json()['items']} == set(map(str, range(8)))


@pytest.mark.parametrize('values', [{}, {'operator_paused': False}, {'gain': None}, {'list': [True, 1]},
                                    {'nested': {'k': 1}}, {'other': 2**64}])
def test_rejects_non_ros_values_and_operator_command(tmp_path, values):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    result = client.post(URL + '?target=jetson', json=dict(name='preset', node='/atd_tune', values=values))
    assert result.status_code == 400
    assert client.get(URL + '?target=jetson').json() == {'items': []}


def test_preset_post_is_one_instance_bound_request_and_requires_readback(tmp_path):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    values = {'speed_kp': 2.5, 'speed_ki': 0}
    body = dict(node='/atd_auto_drive', instance_id='active', values=values, preset=True)
    result = dict(connected=True, identity={'environment': 'jetson', 'instance_id': 'active'}, node=body['node'], applied=True,
                  requested=values, values=values, items=[])
    with patch('atd_api.live_input.bridge_request', return_value=result) as bridge:
        assert client.post(APPLY, json=body).json() == result
        bridge.assert_called_once()
        assert bridge.call_args.args[1:] == ('/live/parameters', 'POST', dict(operation='preset', target='jetson',
                node=body['node'], instance_id='active', preset_values=values))
        for unexpected in (dict(identity={'environment': 'gazebo', 'instance_id': 'active'}),
                           dict(node='/atd_sensor'), dict(values={'speed_kp': 2.5})):
            bridge.return_value = dict(result, **unexpected)
            assert client.post(APPLY, json=body).status_code == 409
        # An earlier bridge echoes a listing when the write key "values" is absent.
        bridge.return_value = dict(node=body['node'], items=[], identity={'instance_id': 'active'})
        assert client.post(APPLY, json=body).status_code == 409
        bridge.reset_mock()
        assert client.post(APPLY, json=dict(body, instance_id='')).status_code == 422
        assert client.post(APPLY, json=dict(body, values={'operator_paused': True})).status_code == 400
        bridge.assert_not_called()
        bridge.side_effect = BridgeUnavailable('timeout')
        assert client.post(APPLY, json=body).status_code == 503
        bridge.assert_called_once()


def test_existing_parameter_read_accepts_optional_names(tmp_path):
    client = TestClient(create_app(tmp_path / 'record', tmp_path / 'result'))
    with patch('atd_api.live_input.bridge_request', return_value={'items': []}) as bridge:
        assert client.get(APPLY + '&node=/atd_auto_drive&names=speed_kp&names=speed_ki').status_code == 200
        assert bridge.call_args.args[-1] == dict(operation='get', node='/atd_auto_drive', names=['speed_kp', 'speed_ki'])
        assert client.get(APPLY + '&node=/atd_auto_drive').status_code == 200
        assert bridge.call_args.args[-1] == dict(operation='get', node='/atd_auto_drive')


def test_ftg_adjustment_only_uses_jetson_bridge(tmp_path):
    client = TestClient(create_app(tmp_path / 'records', tmp_path / 'results'))
    body = dict(operation='compare', instance_id='vehicle', current=[55, 55, 350, 21, 35],
                draft=[30, 55, 150, 41, 20])
    with patch('atd_api.live_input.bridge_request', return_value={'values': body['draft']}) as bridge:
        assert client.post('/api/live/ftg-tuning?target=gazebo', json=body).status_code == 422
        bridge.assert_not_called()
        assert client.post('/api/live/ftg-tuning', json=body).json()['values'] == body['draft']
        assert bridge.call_args.args[1:] == ('/live/ftg-tuning', 'POST', body)
