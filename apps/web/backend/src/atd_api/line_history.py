"""Notebook-only live line trials. A Jetson readback identifies each configuration."""
from contextlib import contextmanager, closing
import json
import math
import re
import sqlite3
import time
from typing import Literal

from fastapi import APIRouter, Request
from pydantic import BaseModel, ConfigDict, Field

from .store import confined, identifier

router = APIRouter(prefix='/maps/{key}/line-history')


@contextmanager
def database(store):
    path = confined(store.state_root, 'line-history.sqlite3', exists=False)
    try:
        with closing(sqlite3.connect(path, timeout=2)) as db:
            db.row_factory = sqlite3.Row
            db.execute('PRAGMA journal_mode=WAL')
            db.execute('PRAGMA synchronous=NORMAL')
            db.execute("""CREATE TABLE IF NOT EXISTS trials (
                id TEXT PRIMARY KEY, map_id TEXT, map_sha256 TEXT, hdmap_sha256 TEXT, session TEXT,
                kind TEXT, action TEXT, requested_at REAL, received_at REAL, previous TEXT,
                bag TEXT, settings TEXT, line TEXT,
                rating TEXT DEFAULT '', favorite INTEGER DEFAULT 0, note TEXT DEFAULT '')""")
            db.execute("""CREATE TABLE IF NOT EXISTS samples (
                id TEXT, tracking TEXT, epoch INTEGER, stamp REAL, x REAL, y REAL, speed REAL,
                lateral REAL, target REAL, bag TEXT, PRIMARY KEY(id, tracking, epoch, stamp)) WITHOUT ROWID""")
            with db:
                yield db
    except sqlite3.Error as exc:
        raise ValueError(f'ライン履歴の保存先を確認してください。{exc}') from exc


def remember(store, response):
    event = response.get('experiment')
    if not event:
        return
    trial = response['revision']
    kind = event['line']
    if not re.fullmatch('[a-f0-9]{32}', trial) or kind not in ('centerline', 'raceline', 'custom'):
        raise ValueError('ラインの版または種類が不正です')
    key = identifier(event['map_id'])
    with database(store) as db:
        if db.execute('SELECT 1 FROM trials WHERE id=?', (trial,)).fetchone():
            return
        if response['kind'] == kind and response['overlay']:
            line = response['overlay']['lines'][kind]
        else:
            ref = store.live_reference(key)
            if any(ref[k] != event[k] for k in ('map_sha256', 'hdmap_sha256')):
                raise ValueError('復帰先の保存地図が一致しません')
            line = ref['document']['lines'][kind]
        db.execute("""INSERT OR IGNORE INTO trials
            (id,map_id,map_sha256,hdmap_sha256,session,kind,action,requested_at,received_at,previous,bag,settings,line)
            VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)""",
            (trial, key, event['map_sha256'], event['hdmap_sha256'], response['session'], kind,
             event['action'], event['requested_at'], time.time(), event['previous'], event.get('bag'),
             json.dumps(line.get('settings', {})), json.dumps(line, allow_nan=False)))


def observe(store, status):
    plan = status.get('planning') or {}
    auto = status.get('auto_drive') or {}
    batch = plan.pop('experiment_samples', [])
    if (not batch or not plan.get('valid') or plan.get('stale') or not plan.get('line_revision')
            or auto.get('publishers') != 1 or not auto.get('session_id')):
        return
    trial = plan['line_revision']
    with database(store) as db:
        row = db.execute('SELECT session,kind,map_id,map_sha256,hdmap_sha256 FROM trials WHERE id=?', (trial,)).fetchone()
        if not row or tuple(row) != (auto['session_id'], plan['line'], plan['map_id'], plan['map_sha256'], plan['hdmap_sha256']):
            return
        recording = (status.get('jetson_overview') or {}).get('recording') or {}
        bag = recording.get('bag_path') if recording.get('state') == 'recording' else None
        source = (trial, plan['session_id'], plan['epoch'])
        last = db.execute('SELECT MAX(stamp) FROM samples WHERE id=? AND tracking=? AND epoch=?', source).fetchone()[0]
        rows = [(*source, *r, bag if r[0] == plan['stamp'] else None) for r in batch
                if len(r) == 6 and all(map(math.isfinite, r)) and (last is None or r[0] > last)]
        if rows:
            db.executemany('INSERT OR IGNORE INTO samples VALUES (?,?,?,?,?,?,?,?,?,?)', rows)


def read_trial(store, key, trial):
    with database(store) as db:
        row = db.execute('SELECT * FROM trials WHERE map_id=? AND id=?', (identifier(key), trial)).fetchone()
        if not row:
            raise ValueError('この地図に該当する実験履歴がありません')
        return dict(dict(row), line=json.loads(row['line']), settings=json.loads(row['settings']))


@router.get('')
def history(key: str, request: Request):
    store = request.app.state.store
    ref = store.live_reference(key)
    with database(store) as db:
        rows = db.execute("""SELECT t.id,t.kind,t.action,t.requested_at,t.received_at,t.bag,t.settings,t.rating,t.note,
            t.favorite,t.map_sha256,t.hdmap_sha256,COUNT(s.stamp) AS count,AVG(ABS(s.lateral)) AS mae,
            MAX(ABS(s.lateral)) AS peak,MAX(s.speed) AS speed,MIN(s.stamp) AS first,MAX(s.stamp) AS last
            FROM trials t LEFT JOIN samples s ON s.id=t.id WHERE t.map_id=? GROUP BY t.id
            ORDER BY t.requested_at DESC""", (key,))
        return [dict(dict(r), settings=json.loads(r['settings']), favorite=bool(r['favorite']),
                     compatible=all(ref[k] == r[k] for k in ('map_sha256','hdmap_sha256'))) for r in rows]


@router.get('/{trial}')
def detail(key: str, trial: str, request: Request):
    store = request.app.state.store
    result = read_trial(store, key, trial)
    with database(store) as db:
        bags = {r[0] for r in db.execute('SELECT DISTINCT bag FROM samples WHERE id=? AND bag IS NOT NULL', (trial,))}
        if result['bag']:
            bags.add(result['bag'])
        rows = db.execute('SELECT tracking,epoch,stamp,x,y,speed,lateral,target FROM samples WHERE id=? ORDER BY stamp', (trial,))
        segments = []
        prior = None
        for row in rows:
            if not prior or row[:2] != prior[:2] or row[2] - prior[2] > .25:
                segments.append([])
            segments[-1].append(row[2:])
            prior = row
    return dict(result, bags=sorted(bags), segments=segments, favorite=bool(result['favorite']))


class Review(BaseModel):
    model_config = ConfigDict(strict=True, extra='forbid')
    rating: Literal['', '◎', '○', '△', '×']
    favorite: bool
    note: str = Field(max_length=2000)


@router.put('/{trial}')
def review(key: str, trial: str, body: Review, request: Request):
    with database(request.app.state.store) as db:
        changed = db.execute('UPDATE trials SET rating=?,favorite=?,note=? WHERE id=? AND map_id=?',
                             (body.rating, body.favorite, body.note, trial, identifier(key)))
        if not changed.rowcount:
            raise ValueError('実験履歴がありません')
    return body
