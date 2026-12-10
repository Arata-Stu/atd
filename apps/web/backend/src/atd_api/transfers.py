"""鍵認証 SSH で bag を受信し、地図を送信する。内容の照合後に公開する。"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import stat
import time
import subprocess
import tempfile
import uuid

from .connection import connection, data_path
from .store import atomic_json, confined, identifier, read_json

OPTIONS = ['-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8',
           '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=3']


def relative(value):
    return data_path(value)


def inventory(root, check=lambda: None, *, digest_paths=None):
    """Validate the tree and hash all files or only the selected relative paths."""
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise ValueError('通常のディレクトリを選択してください')
    files = {}
    for current, dirs, names in os.walk(root, followlinks=False):
        check()
        for name in dirs + names:
            check()
            path = Path(current) / name
            mode = path.lstat().st_mode
            if stat.S_ISLNK(mode):
                raise ValueError('転送対象に symlink は使えません: ' + str(path))
            if stat.S_ISDIR(mode):
                continue
            if not stat.S_ISREG(mode):
                raise ValueError('特殊ファイルは転送できません')
            relative_path = path.relative_to(root).as_posix()
            if digest_paths is not None and relative_path not in digest_paths:
                continue
            digest = hashlib.sha256()
            with path.open('rb') as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                    check()
                    digest.update(chunk)
            files[relative_path] = dict(size=path.stat().st_size, sha256=digest.hexdigest())
    return files


# クライアントから任意の Python / shell を渡す窓口は提供しない。
REMOTE = r'''
import hashlib,json,os,pathlib,re,shutil,stat,sys,time

def path(root,relative=''):
    root=pathlib.Path(root)
    value=pathlib.Path(relative)
    if not root.is_absolute() or value.is_absolute() or '..' in value.parts: raise ValueError('invalid path')
    target=root/value
    current=target
    while current != root:
        if current.is_symlink(): raise ValueError('symlink refused')
        current=current.parent
    if root.is_symlink(): raise ValueError('symlink root refused')
    return target

def inventory(root, report_progress=False):
    files={}
    hashed_bytes=0
    next_report=0.
    def report():
        nonlocal next_report
        if report_progress and time.monotonic() >= next_report:
            print(f'ATD_HASH_PROGRESS {hashed_bytes} {len(files)}', file=sys.stderr, flush=True)
            next_report=time.monotonic()+2.
    if root.is_symlink() or not root.is_dir(): raise ValueError('directory missing')
    for current,dirs,names in os.walk(root,followlinks=False):
        for name in dirs+names:
            p=pathlib.Path(current)/name
            if p.is_symlink(): raise ValueError('symlink refused')
            if p.is_file():
                h=hashlib.sha256()
                with p.open('rb') as f:
                    for data in iter(lambda:f.read(1024*1024),b''):
                        h.update(data)
                        hashed_bytes+=len(data)
                        report()
                files[p.relative_to(root).as_posix()]={'size':p.stat().st_size,'sha256':h.hexdigest()}
                report()
            elif not p.is_dir(): raise ValueError('special file refused')
    return files

def directory_bytes(root):
    size = 0
    directories = [root]
    while directories:
        with os.scandir(directories.pop()) as entries:
            for entry in entries:
                observed = entry.stat(follow_symlinks=False)
                if stat.S_ISDIR(observed.st_mode):
                    directories.append(entry.path)
                elif stat.S_ISREG(observed.st_mode):
                    size += observed.st_size
    return size

try:
    b=json.load(sys.stdin); target=path(b['root'],b.get('relative','')); action=b['action']
    if action=='browse':
        items=[]
        for p in sorted(target.iterdir()):
            if p.name.startswith('.') or p.is_symlink() or not p.is_dir(): continue
            is_bag = (p/'metadata.yaml').is_file()
            size = None
            if is_bag:
                try:
                    size = directory_bytes(p)
                except OSError:
                    pass
            items.append({'name':p.name,'relative':p.relative_to(pathlib.Path(b['root'])).as_posix(),
                          'is_dir':True,'is_bag':is_bag,'bytes':size})
        result={'items':items}
    elif action=='inventory': result={'files':inventory(target, b.get('report_progress', False))}
    elif action=='reserve':
        if not target.name.startswith('.atd-upload-'): raise ValueError('invalid stage')
        root=path(b['root'])
        if not root.parent.is_dir():
            raise ValueError(f'Jetson の地図保存先の親ディレクトリがありません。接続設定で Jetson ホスト上の地図ディレクトリを確認してください: {root}')
        try:
            # 初回は結果保存先の直下に地図ディレクトリだけを作成する。
            root.mkdir(exist_ok=True)
            target.mkdir(exist_ok=False)
        except PermissionError as error:
            raise ValueError(f'Jetson の地図保存先に SSH ユーザーが書き込めません: {root}') from error
        result={'ok':True}
    elif action=='progress':
        if not re.fullmatch(r'\.atd-upload-[a-f0-9]{32}', target.name): raise ValueError('invalid stage')
        bundle=path(target,'bundle')
        size=0
        for current,dirs,names in os.walk(bundle,followlinks=False):
            for name in names:
                observed=(pathlib.Path(current)/name).lstat()
                if stat.S_ISREG(observed.st_mode): size+=observed.st_size
        result={'bytes':size}
    elif action=='publish':
        if not target.name.startswith('.atd-upload-'): raise ValueError('invalid stage')
        source=path(target,'bundle'); dest=path(b['root'],b['destination'])
        if dest.exists(): raise ValueError('destination exists')
        if inventory(source)!=b['files']: raise ValueError('content hash mismatch')
        os.rename(source,dest); target.rmdir(); result={'map':b['destination'],'verified':True}
    elif action=='cleanup':
        if not target.name.startswith('.atd-upload-'): raise ValueError('invalid stage')
        if target.exists(): shutil.rmtree(target)
        result={'ok':True}
    else: raise ValueError('unknown action')
    print(json.dumps(result))
except Exception as e:
    print(json.dumps({'error':str(e)})); sys.exit(1)
'''


def _hash_progress(stderr, offset, previous):
    # TimeoutExpired.stderr は、それまでに受け取った累積バイト列。未完の行は次回へ残す。
    end = stderr.rfind(b'\n', offset) + 1
    if end <= offset:
        return offset, previous
    for line in stderr[offset:end].splitlines():
        match = re.fullmatch(rb'ATD_HASH_PROGRESS (\d{1,20}) (\d{1,20})', line)
        if match:
            size, count = int(match[1]), int(match[2])
            if size >= previous[0] and count >= previous[1]:
                previous = (size, count)
    return end, previous


def request(raw, action, root, relative_path='', task=None, *, timeout=120, **extra):
    p = connection(raw)
    body = dict(action=action, root=root, relative=relative(relative_path), **extra)
    argv = ['ssh', *OPTIONS, '-p', str(p['port']), f"{p['user']}@{p['host']}", 'python3 -c ' + shlex.quote(REMOTE)]
    if task is None:
        try:
            result = subprocess.run(argv, input=json.dumps(body), text=True, capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired as error:
            raise ValueError('SSH 応答がタイムアウトしました。変更要求の結果は未確認です。状態を確認してください') from error
    else:
        tracking_hash = action == 'inventory'
        if tracking_hash:
            body['report_progress'] = True
        payload = json.dumps(body)
        stderr_offset, last_progress = 0, (0, 0)
        process = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
        first, deadline = True, time.monotonic() + timeout
        try:
            while True:
                task.check()
                try:
                    output, errors = process.communicate(payload if first else None, timeout=0.2)
                    break
                except subprocess.TimeoutExpired as pending:
                    first = False
                    now = time.monotonic()
                    if tracking_hash and pending.stderr:
                        stderr_offset, progress = _hash_progress(pending.stderr, stderr_offset, last_progress)
                        if progress != last_progress:
                            last_progress = progress
                            deadline = now + timeout
                    if now >= deadline:
                        if tracking_hash:
                            raise ValueError(f'Jetson 側のファイル照合が {timeout} 秒間進んでいません')
                        raise ValueError('SSH 応答がタイムアウトしました')
            result = subprocess.CompletedProcess(argv, process.returncode, output, errors)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.communicate(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.communicate()
    try:
        response = json.loads(result.stdout)
    except ValueError as error:
        raise ValueError('SSH 応答を確認してください: ' + result.stderr[-1000:]) from error
    if result.returncode or response.get('error'):
        raise ValueError(response.get('error') or result.stderr[-1000:])
    return response


def _received_bytes(root, files):
    size = 0
    for name, expected in files.items():
        try:
            observed = (root / name).lstat()
        except FileNotFoundError:
            continue
        if stat.S_ISREG(observed.st_mode):
            size += min(observed.st_size, expected['size'])
    return size


def _copy(task, argv, files, measure, *, received=0, verification_message='転送完了。ファイルの照合中です'):
    total = sum(entry['size'] for entry in files.values())
    previous_at, transferred = time.monotonic(), received
    next_poll = previous_at + 1.
    task.transfer_progress('copying', received, total)

    def update():
        nonlocal previous_at, transferred, next_poll
        if time.monotonic() < next_poll:
            return
        try:
            observed = measure()
        except (OSError, ValueError):
            observed = None
        now = time.monotonic()
        next_poll = now + 2.
        rate = None
        if type(observed) is int and observed >= 0:
            current = max(transferred, min(observed, total))
            elapsed = now - previous_at
            rate = (current - transferred) / elapsed if elapsed > 0 else None
            previous_at, transferred = now, current
        task.transfer_progress('copying', transferred, total, rate)

    # サンプル間で転送が完了した場合も、コマンドの成功後は全量として照合を始める。
    task.run(argv, on_poll=update)
    task.transfer_progress('verifying', total, total, message=verification_message)
    return total


def pull(store, task, raw, bag):
    p, bag = connection(raw), Path(relative(bag)).as_posix()
    if bag == '.':
        raise ValueError('bag ディレクトリを選択してください')
    with store.lock('bag-pull:' + bag):
        task.check()
        target = confined(store.record_root, bag, exists=False)
        if target.exists():
            raise ValueError('同名の bag があります')
        task.transfer_progress('preparing', message='準備中。Jetson 側の bag を照合しています')
        before = request(p, 'inventory', p['record_root'], bag, task=task)['files']
        if 'metadata.yaml' not in before:
            raise ValueError('metadata.yaml がある録画停止済み bag を選択してください')
        stage = confined(store.record_root, '.atd-pull-' + hashlib.sha256(bag.encode()).hexdigest(), exists=False)
        snapshot = confined(stage, 'source.json', exists=False)
        if stage.exists() and (not snapshot.exists() or read_json(snapshot) != before):
            shutil.rmtree(stage)
        stage.mkdir(mode=0o700, exist_ok=True)
        if not snapshot.exists():
            atomic_json(snapshot, before)
        destination = confined(stage, 'bag', exists=False)
        destination.mkdir(exist_ok=True)
        received = _received_bytes(destination, before)
        if received:
            task.log('前回の受信データを再利用します')
        remote_shell = shlex.join(['ssh', *OPTIONS, '-p', str(p['port'])])
        source = f"{p['user']}@{p['host']}:{p['record_root']}/{bag}/"
        # 公開前の作業領域でのみ途中ファイルに直接書き込み、次回の rsync で再利用する。
        total = _copy(
            task, ['rsync', '-rt', '-s', '--inplace', '--delete', '-e', remote_shell, '--', source, str(destination)],
            before, lambda: _received_bytes(destination, before),
            received=received,
            verification_message='転送完了。Notebook の受信ファイルを照合しています',
        )
        task.check()
        try:
            matched = inventory(destination, task.check) == before
        except ValueError:
            shutil.rmtree(stage)
            raise
        if not matched:
            shutil.rmtree(stage)
            raise ValueError('bag の内容が変化したか、転送後の hash が一致しません')
        task.transfer_progress('verifying', total, total, message='Jetson の元の bag を再照合しています')
        if request(p, 'inventory', p['record_root'], bag, task=task)['files'] != before:
            shutil.rmtree(stage)
            raise ValueError('転送中に Jetson の元の bag の内容が変化しました')
        target.parent.mkdir(parents=True, exist_ok=True)
        target = confined(store.record_root, bag, exists=False)
        if target.exists():
            raise ValueError('受信先が既に存在します')
        task.check()
        os.rename(destination, target)
        shutil.rmtree(stage)
        return dict(record=bag, verified=True)


def pull_batch(store, task, connection, relatives):
    records, failures = [], []
    for index, bag in enumerate(relatives, 1):
        task.check()
        task.state['transfer_batch'] = dict(index=index, count=len(relatives), target=bag)
        task.transfer_progress('preparing', message=f'[{index}/{len(relatives)}] 受信: {bag}')
        try:
            pull(store, task, connection, bag)
        except (OSError, ValueError) as error:
            failures.append(dict(record=bag, reason=str(error)))
            task.log(f'受信失敗: {bag} · {error}')
        else:
            records.append(bag)
            task.log(f'受信済み: {bag}')
        task.state['result'] = dict(records=records, failures=failures,
                                    record=records[-1] if records else None, verified=not failures)
        task.persist()
    return task.state['result']


def push(store, task, raw, key):
    p, key = connection(raw), identifier(key)
    from .exports import export_map
    task.transfer_progress('preparing', message='準備中。送信する地図を確定しています')
    export_map(store, key)
    source = confined(store.maps_root, key)
    stage = '.atd-upload-' + uuid.uuid4().hex
    # 保存中の編集を取り込まないようローカル snapshot を固定する。
    with tempfile.TemporaryDirectory(prefix='.atd-map-push-', dir=store.state_root) as temporary:
        bundle = Path(temporary) / 'bundle'
        inventory(source, task.check)
        shutil.copytree(source, bundle)
        expected = inventory(bundle, task.check)
        try:
            # mkdir 後に応答が失われても、自分の UUID 一時領域を掃除する。
            request(p, 'reserve', p['map_root'], stage)
            _copy(task, ['scp', *OPTIONS, '-P', str(p['port']), '-r', str(bundle),
                         f"{p['user']}@{p['host']}:{p['map_root']}/{stage}/"], expected,
                  lambda: request(p, 'progress', p['map_root'], stage, task=task, timeout=2).get('bytes'))
            task.check()
            return request(p, 'publish', p['map_root'], stage, destination=key, files=expected)
        finally:
            try:
                request(p, 'cleanup', p['map_root'], stage)
            except (ValueError, OSError, subprocess.TimeoutExpired) as error:
                task.log('転送の一時領域の掃除は未確認です: ' + str(error))
