"""Notebook に保存済みの rosbag の Jetson 負荷解析。"""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from fastapi import APIRouter, Request

from .manual_drive_replay import Selection, recording
from .store import confined, read_json


router = APIRouter(prefix='/jetson-bag-diagnostics')


def report_path(store, source):
    return confined(store.state_root, f'jetson-bag-diagnostics/v1-{source.index.stem}.json', exists=False)


@router.get('')
def report(request: Request, bag: str):
    store = request.app.state.store
    path = report_path(store, recording(store, bag))
    return dict(report=read_json(path) if path.is_file() else None)


@router.post('')
def start(request: Request, choice: Selection):
    store, jobs = request.app.state.store, request.app.state.jobs
    source = recording(store, choice.bag)
    return jobs.start('jetson_bag_diagnostics', dict(bag=source.bag, resource=source.resource),
                      ['record:' + source.bag], 'Jetson 負荷の解析 · ' + source.bag)


def execute(store, task, payload):
    source = recording(store, payload['bag'])
    if source.resource != payload['resource']:
        raise ValueError('選択後に bag が変更されました')
    report_file = report_path(store, source)
    report_file.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.reading-', dir=report_file.parent) as working:
        output = Path(working) / 'diagnosis.json'
        task.run(['ros2', 'run', 'atd_web_bridge', 'diagnose_jetson_bag',
                  '--bag', str(source.directory), '--output', str(output)])
        if recording(store, source.bag).resource != source.resource:
            raise ValueError('解析中に bag が変更されました')
        task.check()
        os.replace(output, report_file)
    return dict(bag=source.bag)
