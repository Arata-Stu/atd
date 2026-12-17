"""cuVSLAM 保存地図から、再生せずに編集用の特徴点と最終軌跡を取り出す。"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

import numpy as np


# 保存時のカメラ軸から ROS の基準（前・左・上）への回転。
_BASES = {
    'legacy': np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]]),
    'opencv': np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]),
    'ros': np.eye(3),
}
_POSITION_TOLERANCE = 0.001  # m
_MIN_DOT = math.cos(math.radians(0.05) / 2)


def _digest(path, check, copy_to=None):
    if path.is_symlink() or not path.is_file() or not path.stat().st_size:
        raise ValueError(f'{path.name} は空でない通常ファイルが必要です')
    sha = hashlib.sha256()
    with path.open('rb') as stream:
        while block := stream.read(1024 * 1024):
            check()
            sha.update(block)
            if copy_to is not None:
                copy_to.write(block)
    return sha.hexdigest()


def _run(extractor, work, check):
    # NVIDIA のツールは作業ディレクトリに map.json を書き出す。
    check()
    with subprocess.Popen([str(extractor.resolve()), '--map_path=' + str(work / 'cuvslam_map')],
                          cwd=work, stdin=subprocess.DEVNULL) as proc:
        try:
            while proc.poll() is None:
                check()
                try:
                    proc.wait(timeout=.15)
                except subprocess.TimeoutExpired:
                    continue
        finally:
            if proc.poll() is None:
                proc.kill()
        check()
        if proc.returncode != 0:
            raise ValueError(f'map_extractor が終了コード {proc.returncode} で失敗しました')
    path = work / 'map.json'
    if path.is_symlink() or not path.is_file():
        raise ValueError('map_extractor が map.json を出力しませんでした')
    try:
        return json.loads(path.read_bytes())
    except (ValueError, RecursionError) as exc:
        raise ValueError('map_extractor の map.json を読み込めません') from exc


def _vectors(rows, field, components='xyz'):
    data = [[row[field][axis] for axis in components] for row in rows]
    if any(type(v) not in (int, float) for vector in data for v in vector):
        raise ValueError('map_extractor の座標または姿勢に数値以外の値があります')
    return np.asarray(data, dtype=float)


def _coordinates(points):
    if not np.isfinite(points).all() or (abs(points) > 1e6).any():
        raise ValueError('保存地図または軌跡の座標が不正です')
    return points


def _quaternions(q):
    if not np.isfinite(q).all() or (abs(q) > 1.0001).any():
        raise ValueError('保存地図または軌跡の四元数が不正です')
    norms = np.linalg.norm(q, axis=1, keepdims=True)
    if (abs(norms - 1.) > 1e-4).any():
        raise ValueError('保存地図または軌跡の四元数のノルムが不正です')
    return q / norms


def _basis(poses, trajectory):
    positions = _coordinates(_vectors(poses, 'translation'))
    quats = _quaternions(_vectors(poses, 'quaternion', 'xyzw'))
    path = _coordinates(trajectory[:, 1:4])
    rotations = _quaternions(trajectory[:, 4:])
    # キーフレーム時刻は出力されない。X 順の索引で近傍を探し、同じ位置で
    # 方位が異なる場合も含め、全キーフレームに時系列順で一致する姿勢を探す。
    index = np.argsort(path[:, 0])
    xs = path[index, 0]
    matches = []
    for name, base in _BASES.items():
        previous = -1
        # 軸回転 C に対する C R C^T は四元数のベクトル部分だけが回転する。
        q = np.column_stack((quats[:, :3] @ base.T, quats[:, 3]))
        for point, rotation in zip(positions @ base.T, q):
            lo, hi = np.searchsorted(xs, [point[0] - _POSITION_TOLERANCE, point[0] + _POSITION_TOLERANCE])
            candidates = index[lo:hi]
            close = np.linalg.norm(path[candidates] - point, axis=1) < _POSITION_TOLERANCE
            aligned = abs(rotations[candidates] @ rotation) > _MIN_DOT  # q と -q は同じ姿勢
            valid = candidates[(candidates > previous) & close & aligned]
            if not valid.size:
                break
            previous = valid.min()
        else:
            matches.append(name)
    if len(matches) != 1:
        raise ValueError('保存地図の全キーフレームと最適化済み軌跡から座標軸を一意に確認できません')
    return matches[0]


def _rows(data, field, id_field):
    rows = data[field]
    if not isinstance(rows, list) or not 1 <= len(rows) <= 5_000_000:
        raise ValueError(f'map_extractor の {field} の件数が不正です')
    ids = [row[id_field] for row in rows]
    if any(type(key) is not int for key in ids) or len(set(ids)) != len(ids):
        raise ValueError(f'map_extractor の {field} の ID に不正または重複があります')
    return sorted(rows, key=lambda row: row[id_field])


def _cloud(data, trajectory, map_id, mdb_sha, tum_sha):
    try:
        poses = _rows(data, 'poses', 'keyframe_id')
        name = _basis(poses, trajectory)
        landmarks = _rows(data, 'landmarks', 'id')
        points = _coordinates(_vectors(landmarks, 'pose'))
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError('map_extractor の特徴点またはキーフレームの形式が不正です') from exc
    # capture と同じ表示上限。検証済みの再ローカライズとは区別する。
    stride = math.ceil(len(points) / 250_000)
    provenance = dict(map_id=map_id, method='map_extractor', localized_in_existing_map=False,
                      source_mdb_sha256=mdb_sha, trajectory_sha256=tum_sha,
                      basis=name, keyframes=len(poses))
    return dict(frame='map', points=(points[::stride] @ _BASES[name].T).tolist(),
                trajectory=trajectory[:, 1:4].tolist(), source_count=len(points),
                display_stride=stride, provenance=provenance)


def extract_landmarks(mdb, tum, extractor, *, map_id, check=lambda: None, work_dir=None):
    """data.mdb のコピーと同じ生成時の最適化済み TUM を照合し、編集用 cloud を返す。"""
    mdb, tum, extractor = map(Path, (mdb, tum, extractor))
    check()
    try:
        with tempfile.TemporaryDirectory(prefix='.landmarks-', dir=work_dir) as tmp:
            work = Path(tmp).resolve()
            copy = work / 'cuvslam_map' / 'data.mdb'
            copy.parent.mkdir()
            with copy.open('xb') as stream:
                mdb_sha = _digest(mdb, check, stream)
            tum_sha = _digest(tum, check)
            try:
                trajectory = np.loadtxt(tum, ndmin=2)
            except ValueError as exc:
                raise ValueError('最適化済み TUM の書式が不正です') from exc
            if (not len(trajectory) or trajectory.shape[1] != 8 or not np.isfinite(trajectory[:, 0]).all()
                    or (np.diff(trajectory[:, 0]) <= 0).any()):
                raise ValueError('最適化済み TUM の時刻または列数が不正です')
            data = _run(extractor, work, check)
            cloud = _cloud(data, trajectory, map_id, mdb_sha, tum_sha)
            if (_digest(copy, check) != mdb_sha or _digest(mdb, check) != mdb_sha
                    or _digest(tum, check) != tum_sha):
                raise ValueError('特徴点の抽出中に保存地図または軌跡が変更されました')
            check()
            return cloud
    except OSError as exc:
        raise ValueError(f'map_extractor の起動または保存地図・軌跡の読み書きに失敗しました（{exc}）') from exc
