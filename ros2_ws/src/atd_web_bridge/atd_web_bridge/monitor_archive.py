"""Read-only, stdlib only. Also run over SSH after the ROS bridge has stopped."""
import json
from pathlib import Path
import re
import struct
import time
import zlib

ROOT = Path('/data/results/runs/monitoring')
ID = re.compile(
    r'(?:[0-9]{8}T[0-9]{6}Z-|[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}_'
    r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}_(?:light|diagnostic|trace)_)[a-f0-9]{12}')
ENTRY = struct.Struct('<QI')
LIMIT = 512 * 1024
STALE_MS = 3500


def _file(root, name):
    path = root / name
    if path.is_symlink() or not path.is_file():
        raise ValueError('監視データが見つかりません')
    return path


def _directory(root, session):
    if not isinstance(session, str) or not ID.fullmatch(session):
        raise ValueError('監視セッション ID が不正です')
    directory = root / session
    if root.is_symlink() or directory.is_symlink() or not directory.is_dir():
        raise ValueError('監視セッションが見つかりません')
    return directory


def _summary(directory):
    with _file(directory, 'session.json').open('rb') as file:
        meta = json.loads(file.read(2048))
    return dict(id=directory.name, profile=str(meta['profile'])[:64], mode=str(meta['mode'])[:16],
                started_ms=int(meta['started_ms']), frames=_file(directory, 'index').stat().st_size // ENTRY.size)


def sessions(root, gazebo=False):
    rows = []
    if root.is_dir() and not root.is_symlink():
        for name in (p.name for p in root.iterdir() if ID.fullmatch(p.name)):
            try:
                row = _summary(_directory(root, name))
                if not gazebo or row['profile'].startswith('gazebo'):
                    rows.append(row)
            except (ValueError, OSError, KeyError, TypeError, OverflowError, RecursionError):
                continue
    rows.sort(key=lambda row: (row['started_ms'], row['id']), reverse=True)
    return {'sessions': rows[:200]}


def history(root, session, index):
    directory = _directory(root, session)
    with _file(directory, 'index').open('rb') as offsets:
        total = offsets.seek(0, 2) // ENTRY.size
        if type(index) is not int or not 0 <= index < total:
            raise ValueError('指定した時点の監視記録がありません')
        offsets.seek(index * ENTRY.size)
        start, size = ENTRY.unpack(offsets.read(ENTRY.size))
    if size > LIMIT + 1024:
        raise ValueError('監視データのサイズが不正です')
    with _file(directory, 'frames.zlib').open('rb') as frames:
        frames.seek(start)
        decoder = zlib.decompressobj()
        raw = decoder.decompress(frames.read(size), LIMIT + 1)
    if not decoder.eof or len(raw) > LIMIT:
        raise ValueError('監視データが途中で切れています')
    frame = json.loads(raw)
    if not isinstance(frame, dict) or frame.get('session') != session or frame.get('index') != index:
        raise ValueError('監視セッションの対応が不正です')
    return dict(frame=frame, total=total, index=index, message='')


def status(root=ROOT, expected=''):
    try:
        session = expected
        if not session:
            with _file(root, 'latest').open('r') as file:
                session = file.read(96).strip()
        directory = _directory(root, session)
        if (directory / 'ended').exists():
            raise ValueError('監視停止中')
        index = _summary(directory)['frames'] - 1
        frame = history(root, session, index)['frame']
        if 0 <= time.time_ns() // 1_000_000 - frame['time_ms'] <= STALE_MS:
            return dict(connected=True, message='', frame=frame)
    except (ValueError, OSError, TypeError, KeyError, OverflowError, RecursionError, struct.error, zlib.error):
        pass
    return dict(connected=False, message='監視停止中または更新待ちです。起動時の監視モードと保存先を確認してください。', frame=None)


if __name__ == '__main__':
    import sys
    query = json.load(sys.stdin)
    root = Path(query['root'])
    result = sessions(root) if query['operation'] == 'sessions' else history(root, query['session'], query['index'])
    print(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(',', ':')))
