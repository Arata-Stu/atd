import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from atd_api import jobs as jobs_module
from atd_api.jobs import Cancelled, Task, measure_stage
from atd_api.main import create_app
from atd_api.store import atomic_json


@pytest.mark.parametrize(('error', 'status'), [(ValueError('failed'), 'failed'), (Cancelled('stopped'), 'cancelled')])
def test_stage_timings_survive_failed_jobs_and_are_visible_in_history(tmp_path, monkeypatch, error, status, capsys):
    app = create_app(tmp_path / 'record', tmp_path / 'results')
    jobs = app.state.jobs
    started = time.time()
    key = 'timed'
    atomic_json(jobs.root / (key + '.json'), dict(id=key, status='starting', started=started, resources=[]))
    atomic_json(jobs.root / 'legacy.json', dict(id='legacy', status='succeeded', started=started - 5, resources=[]))
    ticks = iter((1.0, 3.5, 5.0, 8.0))
    monkeypatch.setattr(jobs_module, 'time', SimpleNamespace(time=time.time, monotonic=lambda: next(ticks)))
    monkeypatch.setattr(jobs_module, 'identity', lambda _: 'worker')

    task = Task(jobs, key)
    with measure_stage(task, '準備', completed='準備完了（{seconds:.1f} 秒）'):
        pass
    setup = {'label': '準備', 'seconds': 2.5}
    assert jobs.get(key)['timings'] == [setup]
    with pytest.raises(type(error)) as caught:
        with measure_stage(task, '地図生成', completed='地図生成完了'):
            raise error
    assert caught.value is error
    task.state.update(status=status, finished=started + 8, elapsed_seconds=8, message=str(error))
    task.persist()
    timings = [setup, {'label': '地図生成', 'seconds': 3.0}]
    with TestClient(app) as client:
        assert client.get('/api/jobs/timed').json()['timings'] == timings
        recent = {job['id']: job for job in client.get('/api/jobs').json()['items']}
        assert recent[key]['timings'] == timings
        history = {job['id']: job for job in client.get('/api/jobs/history').json()['items']}
        assert history[key] == dict(id=key, title=key, status=status, started=started, finished=started + 8,
                                    elapsed_seconds=8, timings=timings)
        assert history['legacy']['finished'] is None
        assert 'elapsed_seconds' not in history['legacy'] and 'timings' not in history['legacy']
    assert capsys.readouterr().out == '準備完了（2.5 秒）\n'
