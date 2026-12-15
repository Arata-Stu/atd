import json
from pathlib import Path
import shlex
import subprocess
import sys
from unittest.mock import patch
import zlib

from fastapi.testclient import TestClient
import pytest

from atd_api import monitoring
from atd_api.main import create_app

SESSION = '20261214T001020Z-999999999abc'
URL = '/api/live/monitoring/'


@pytest.fixture(params=[SESSION, '2026-12-16_14-25-30_vslam-vo-640x480x30_diagnostic_abcdef012345'])
def session(request):
    return request.param


@pytest.fixture
def client(tmp_path, session):
    app = create_app(tmp_path / 'bags', tmp_path)
    app.state.store.save_connection({'host': 'jetson.local', 'map_root': str(tmp_path / 'maps')})
    directory = tmp_path / 'runs/monitoring' / session
    directory.mkdir(parents=True)
    (directory / 'session.json').write_text(json.dumps(dict(profile='ftg', mode='light', started_ms=1)))
    data = zlib.compress(json.dumps(dict(session=session, index=0, metrics=[], time_ms=1)).encode())
    (directory / 'frames.zlib').write_bytes(data)
    (directory / 'index').write_bytes(monitoring._archive['ENTRY'].pack(0, len(data)))
    return TestClient(app)


def test_live_reports_stopped_and_uses_bridge_only(client):
    with patch.object(monitoring, 'bridge_request', return_value={'frame': None, 'connected': True}) as call:
        result = client.get(URL + 'status').json()
        assert not result['connected']
        assert call.call_args.args[1] == '/live/monitoring/status'
    with patch.object(monitoring, 'gazebo_request', return_value={'frame': {'index': 4}}):
        assert client.get(URL + 'status?target=gazebo').json()['frame']['index'] == 4
    assert not client.get(URL + 'status?target=notebook').json()['connected']
    assert client.get(URL + 'status?target=unknown').status_code == 422
    assert client.post(URL + 'status').status_code == 405


def test_saved_ssh_reader_after_bringup_stops(client, session):
    run = subprocess.run

    def local_ssh(command, **kwargs):
        assert command[0] == 'ssh' and 'StrictHostKeyChecking=yes' in command
        assert session not in command[-1]
        _, flag, source = shlex.split(command[-1])
        return run([sys.executable, flag, source], **kwargs)

    with patch('subprocess.run', side_effect=local_ssh) as ssh:
        for target in ('jetson', 'notebook'):
            assert client.get(URL + 'sessions', params=dict(target=target)).json()['sessions'][0]['id'] == session
            saved = client.get(URL + 'history', params=dict(session=session, target=target))
            assert saved.json()['frame']['index'] == 0
        for bad in ('../test', session + '/x', 'x;cat'):
            assert client.get(URL + 'history', params=dict(session=bad)).status_code == 422
        assert client.get(URL + 'history', params=dict(session=session, index=-1)).status_code == 422
        assert ssh.call_count == 2
