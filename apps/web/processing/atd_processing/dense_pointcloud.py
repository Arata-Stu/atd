"""Export the surface vertices of an Nvblox PLY as an XYZ PCD."""

import math
import os
from pathlib import Path

import numpy as np


_PLY_ENDIAN = {'ascii': '=', 'binary_little_endian': '<', 'binary_big_endian': '>'}
_PLY_TYPES = {
    'char': 'i1', 'uchar': 'u1', 'short': 'i2', 'ushort': 'u2',
    'int': 'i4', 'uint': 'u4', 'float': 'f4', 'double': 'f8',
    'int8': 'i1', 'uint8': 'u1', 'int16': 'i2', 'uint16': 'u2',
    'int32': 'i4', 'uint32': 'u4', 'float32': 'f4', 'float64': 'f8',
}


def _read_ply_header(stream):
    if stream.readline().strip() != b'ply':
        raise ValueError('PLY の先頭行が不正です')
    layout = None
    vertex_count = 0
    properties = []
    element = None
    try:
        for line in stream:
            fields = line.decode('ascii').split()
            match fields:
                case ['format', name, '1.0'] if name in _PLY_ENDIAN and layout is None:
                    layout = name
                case ['element', 'vertex', count] if element is None:
                    element = 'vertex'
                    vertex_count = int(count)
                case ['element', 'vertex', _]:
                    raise ValueError('PLY の最初の要素が頂点ではありません')
                case ['element', name, _]:
                    element = name
                case ['property', kind, name] if element == 'vertex' and kind in _PLY_TYPES:
                    properties.append((name, _PLY_TYPES[kind]))
                case ['property', *_] if element == 'vertex':
                    raise ValueError('PLY 頂点に未対応のプロパティがあります')
                case ['end_header']:
                    break
        else:
            raise ValueError('PLY ヘッダーの終端がありません')
    except UnicodeDecodeError as error:
        raise ValueError('PLY ヘッダーの文字形式が不正です') from error
    names = {name for name, _ in properties}
    if layout is None or vertex_count <= 0 or not {'x', 'y', 'z'} <= names or len(names) != len(properties):
        raise ValueError('PLY に有効な XYZ 頂点の宣言がありません')
    endian = _PLY_ENDIAN[layout]
    dtype = np.dtype([(name, endian + kind) for name, kind in properties])
    return layout, vertex_count, dtype


def _read_vertices(mesh_path):
    with mesh_path.open('rb') as stream:
        layout, vertex_count, dtype = _read_ply_header(stream)
        remaining = os.fstat(stream.fileno()).st_size - stream.tell()
        if layout == 'ascii':
            if remaining < vertex_count:
                raise ValueError('PLY の頂点データが不足しています')
            try:
                vertices = np.loadtxt(stream, dtype=dtype, max_rows=vertex_count, comments=None, ndmin=1)
            except ValueError as error:
                raise ValueError('PLY の頂点データを読み込めません') from error
        else:
            if remaining < vertex_count * dtype.itemsize:
                raise ValueError('PLY の頂点データが不足しています')
            vertices = np.fromfile(stream, dtype=dtype, count=vertex_count)
        if len(vertices) != vertex_count:
            raise ValueError('PLY の頂点数がヘッダーと一致しません')
    with np.errstate(over='ignore'):
        points = np.column_stack([vertices[axis] for axis in ('x', 'y', 'z')]).astype('<f4', copy=False)
    if not np.isfinite(points).all():
        raise ValueError('PLY に有限な float32 で表せない XYZ 座標があります')
    return points


def _voxel_vertices(points, voxel_size):
    with np.errstate(over='ignore'):
        scaled = points.astype(np.float64) / voxel_size
    if np.max(np.abs(scaled)) >= 2**52:
        raise ValueError('XYZ 座標に対してボクセル幅が小さすぎます')
    cells = np.floor(scaled)
    offset = scaled - cells - 0.5
    distance_squared = np.sum(offset * offset, axis=1)
    # Keep an observed surface vertex nearest the cell center so distinct surfaces are not averaged together.
    order = np.lexsort((points[:, 2], points[:, 1], points[:, 0], distance_squared,
                        cells[:, 2], cells[:, 1], cells[:, 0]))
    ordered_cells = cells[order]
    first_in_cell = np.r_[True, np.any(ordered_cells[1:] != ordered_cells[:-1], axis=1)]
    return points[order[first_in_cell]]


def export_pointcloud(mesh_path, output_path, *, voxel_size=0.05):
    """Extract one existing vertex per metric voxel and create a binary XYZ PCD."""
    if isinstance(voxel_size, bool) or not math.isfinite(voxel_size) or voxel_size <= 0:
        raise ValueError('ボクセル幅には有限の正数を指定してください')
    points = _read_vertices(Path(mesh_path))
    kept = _voxel_vertices(points, voxel_size)
    count = len(kept)
    header = ('# .PCD v0.7 - Point Cloud Data file format\n'
              'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n')
    with Path(output_path).open('xb') as stream:
        stream.write(header.encode('ascii'))
        kept.tofile(stream)
    return dict(point_count=count, source_point_count=len(points), voxel_size_m=float(voxel_size),
                bounds_m=dict(min=kept.min(axis=0).tolist(), max=kept.max(axis=0).tolist()))
