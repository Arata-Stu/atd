"""次回起動用の車両校正と FF 表を、bridge の設定先だけに配置する。"""
from contextlib import contextmanager, ExitStack
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import uuid

from atd_control.speed import FeedforwardTable, MAP_DRIVE_MAX_SPEED_MPS
from atd_vehicle_interface.auto_calibration import AutoCalibration, read_calibration_yaml


def _validate(text, document):
    if not isinstance(text, str) or not isinstance(document, dict):
        raise ValueError('車両校正 YAML と FF 表を指定してください')
    data = read_calibration_yaml(text)
    table = FeedforwardTable.from_document(document)
    if table.normalized and (table.gain_scale <= 0 or not math.isfinite(1. / table.gain_scale)):
        raise ValueError('正規化スロットルの差が小さすぎてゲインを換算できません')
    calibration = AutoCalibration.from_document(data, table)
    bounds = table.forward_raw_bounds(MAP_DRIVE_MAX_SPEED_MPS)
    if bounds is None:
        raise ValueError('実車の速度上限以下で FF 表を使用できません')
    if not table.normalized:
        raw, _ = calibration.throttle
        if max(raw[0], bounds[0]) > min(raw[-1], bounds[-1]):
            raise ValueError('実測した CH2 raw と FF 表の使用範囲が重なりません')
    encoded = json.dumps(document, ensure_ascii=False, sort_keys=True, allow_nan=False, separators=(',', ':'))
    return text.encode('utf-8'), (encoded + '\n').encode('utf-8')


def _require_idle(node):
    names = {'atd_speed_control', 'atd_auto_drive', 'atd_ftg_drive', 'depth_ftg'}
    topics = ('speed_control_topic', 'auto_drive_topic', 'ftg_preview_topic')
    if (any(name in names for name, _ in node.get_node_names_and_namespaces())
            or any(node.count_publishers(node.settings[key]) for key in topics)):
        raise ValueError('速度監視・自動走行・FTG を終了し、input で起動して配置してください')


@contextmanager
def _locked(paths, writing):
    # 異なる bridge プロセスでも順序を揃え、GET ではディレクトリを作らない。
    with ExitStack() as stack:
        directories = []
        for directory in sorted({path.parent for path in paths}):
            if writing:
                directory.mkdir(parents=True, exist_ok=True)
            try:
                fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            except FileNotFoundError:
                if writing:
                    raise
                continue
            stack.callback(os.close, fd)
            fcntl.flock(fd, fcntl.LOCK_EX if writing else fcntl.LOCK_SH)
            directories.append(fd)
        yield directories


def _read(path):
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return None
    with os.fdopen(fd, 'rb') as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError('配置先には通常ファイルが必要です')
        return stream.read()


def _snapshot(paths):
    contents = tuple(_read(path) for path in paths)
    # 未配置と空ファイルを区別し、片方だけの変更でも競合とする。
    digests = [hashlib.sha256(data).hexdigest() if data is not None else '-' for data in contents]
    revision = hashlib.sha256('/'.join(digests).encode()).hexdigest()
    return contents, revision


def _status(contents, revision):
    text, table_data = contents
    result = dict(revision=revision, yaml_present=text is not None, ff_present=table_data is not None)
    if table_data is not None:
        try:
            table = FeedforwardTable.from_document(json.loads(table_data))
        except (ValueError, TypeError, OverflowError, RecursionError):
            pass  # 壊れた旧ファイルも版を取得し、バックアップしてから置換できる。
        else:
            result.update(run_id=table.run_id, proposal_sha256=table.proposal_sha256)
    return result


def _write_new(path, data):
    with path.open('xb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def _commit(node, paths, old, new, directories):
    transaction = uuid.uuid4().hex
    staged = [path.with_name(f'.{path.name}.{transaction}.tmp') for path in paths]
    backups = [path.with_name(f'.{path.name}.{transaction}.bak') for path in paths]
    replaced = []
    try:
        for i in range(2):
            _write_new(staged[i], new[i])
            if old[i] is not None:
                _write_new(backups[i], old[i])
        for fd in directories:
            os.fsync(fd)
        _require_idle(node)
        for i, path in enumerate(paths):
            if _read(path) != old[i]:
                raise ValueError('配置先が変更されました。現在の設定を再取得してください')
            os.replace(staged[i], path)
            replaced.append(i)
        for fd in directories:
            os.fsync(fd)
        actual, revision = _snapshot(paths)
        if actual != new:
            raise ValueError('配置後の設定の照合に失敗しました')
        return revision
    except Exception:
        errors = []
        for i in reversed(replaced):
            try:
                if _read(paths[i]) != new[i]:
                    errors.append(paths[i])
                elif old[i] is None:
                    paths[i].unlink()
                else:
                    os.replace(backups[i], paths[i])
            except (OSError, ValueError):
                errors.append(paths[i])
        if errors:
            raise ValueError(f'配置途中で復元できませんでした。起動前に保存先とバックアップ {transaction} を確認してください')
        raise
    finally:
        for path in staged:
            path.unlink(missing_ok=True)


def drive_files(node, method, body):
    paths = tuple(Path(node.settings[key]).absolute() for key in ('auto_calibration_path', 'feedforward_path'))
    paths = tuple(path.parent.resolve() / path.name for path in paths)
    if (paths[0] == paths[1] or any(path.is_symlink() for path in paths)
            or all(path.exists() for path in paths) and paths[0].samefile(paths[1])):
        raise ValueError('車両校正と FF 表には別々の通常ファイルを指定してください')
    writing = method == 'POST'
    if writing:
        if (set(body) != {'instance_id', 'revision', 'yaml', 'table'}
                or not isinstance(body['revision'], str) or not re.fullmatch('[0-9a-f]{64}', body['revision'])):
            raise ValueError('配置には現在の版と車両校正 YAML・FF 表が必要です')
        new = _validate(body['yaml'], body['table'])
        _require_idle(node)
    with _locked(paths, writing) as directories:
        old, revision = _snapshot(paths)
        if not writing:
            return _status(old, revision)
        if body['revision'] != revision:
            raise ValueError('車両校正または FF 表が変更されました。現在の設定を再取得してください')
        if old != new:
            revision = _commit(node, paths, old, new, directories)
        return dict(saved=True, revision=revision, proposal_sha256=body['table']['proposal_sha256'],
                    message='車両校正 YAML と FF 表を保存しました。次回の起動時に読み込まれます。')
