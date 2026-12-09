import json
from pathlib import Path
import shutil
import subprocess
import sys
from unittest.mock import Mock

import pytest

from atd_api import transfers
from atd_api.store import Store


SSH = dict(host='jetson', user='admin', port=22, record_root='/bags', map_root='/maps')


def test_remote_inventory_reports_hashed_data_without_changing_manifest(tmp_path):
    (tmp_path / 'bag.mcap').write_bytes(b'x' * (2 * 1024 * 1024))
    body = dict(action='inventory', root=str(tmp_path))
    for progress in (False, True):
        run = subprocess.run([sys.executable, '-c', transfers.REMOTE],
                             input=json.dumps(dict(body, report_progress=progress)),
                             text=True, capture_output=True, check=True)
        assert json.loads(run.stdout) == {'files': transfers.inventory(tmp_path)}
        if progress:
            assert 'ATD_HASH_PROGRESS 1048576 0\n' in run.stderr
        else:
            assert not run.stderr


@pytest.mark.parametrize('advances', [True, False])
def test_hash_timeout_tracks_completed_work_not_elapsed_time(monkeypatch, advances):
    now = 0.
    process = Mock(pid=1234, returncode=0)
    payloads = []
    # A partial next record can arrive with the previous one. Repeated counters and SSH
    # diagnostics must not keep an idle inventory alive.
    samples = [
        (60., b'ATD_HASH_PROGRESS 128 0\nATD_HASH_'),
        (150., b'ATD_HASH_PROGRESS 128 0\nATD_HASH_PROGRESS 256 0\n' if advances else
               b'ATD_HASH_PROGRESS 128 0\nATD_HASH_PROGRESS 128 0\n'),
        (210., b'ATD_HASH_PROGRESS 128 0\nATD_HASH_PROGRESS 256 0\nconnection message\n' if advances else
               b'ATD_HASH_PROGRESS 128 0\nATD_HASH_PROGRESS 128 0\nconnection message\n'),
    ]

    def communicate(payload=None, timeout=None):
        nonlocal now
        if payload:
            payloads.append(json.loads(payload))
        if timeout == .2 and samples:
            now, stderr = samples.pop(0)
            raise subprocess.TimeoutExpired('ssh', timeout, stderr=stderr)
        return '{"files": {}}', ''

    process.communicate.side_effect = communicate
    process.poll.return_value = 0 if advances else None
    monkeypatch.setattr(transfers.time, 'monotonic', lambda: now)
    monkeypatch.setattr(subprocess, 'Popen', lambda *_args, **_kwargs: process)
    terminate = Mock()
    monkeypatch.setattr(transfers.os, 'killpg', terminate)
    if advances:
        assert transfers.request(SSH, 'inventory', '/bags', 'bag', task=Mock()) == {'files': {}}
        terminate.assert_not_called()
    else:
        with pytest.raises(ValueError, match='120 秒間進んでいません'):
            transfers.request(SSH, 'inventory', '/bags', 'bag', task=Mock())
        terminate.assert_called_once_with(process.pid, transfers.signal.SIGTERM)
    assert payloads == [dict(action='inventory', root='/bags', relative='bag', report_progress=True)]


@pytest.mark.parametrize('changed', ['local', 'remote', None])
def test_pull_verifies_both_sides_before_publishing(tmp_path, monkeypatch, changed):
    store = Store(tmp_path / 'local' / 'bags', tmp_path / 'results')
    bag = tmp_path / 'remote' / 'track'
    bag.mkdir(parents=True)
    (bag / 'metadata.yaml').write_text('metadata')
    (bag / 'record.mcap').write_bytes(b'data')
    task = Mock()

    def copy(argv, *, on_poll):
        received = Path(argv[-1])
        shutil.copytree(bag, received, dirs_exist_ok=True)
        if changed:
            ((bag if changed == 'remote' else received) / 'record.mcap').write_bytes(b'edit')

    task.run.side_effect = copy
    monkeypatch.setattr(transfers, 'request', lambda *args, **kwargs: {'files': transfers.inventory(bag)})
    if changed:
        with pytest.raises(ValueError, match='変化'):
            transfers.pull(store, task, SSH, 'track')
        assert not (store.record_root / 'track').exists()
    else:
        assert transfers.pull(store, task, SSH, 'track') == dict(record='track', verified=True)
    assert not list(store.record_root.glob('.atd-pull-*'))
    messages = [call.kwargs.get('message', '') for call in task.transfer_progress.call_args_list]
    assert any('Notebook' in text for text in messages)
    assert any('Jetson の元' in text for text in messages) == (changed != 'local')
    assert not list(store.record_root.glob('.atd-pull-*'))
