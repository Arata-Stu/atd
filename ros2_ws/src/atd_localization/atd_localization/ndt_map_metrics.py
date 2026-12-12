"""Measure density and NDT cell support in an ATD binary XYZ PCD."""

from collections import Counter, defaultdict
from itertools import product
import math
from pathlib import Path
from random import Random
from struct import Struct


XYZ = Struct('<fff')
SPACING_RADIUS_M = .25
SPACING_SAMPLE_LIMIT = 2048
MIN_VOXEL_POINTS = 6
# CUDA NDT reserves room for looking up the adjacent cells.
MIN_CELL, MAX_CELL = -2147483647, 2147483646


def _read_header(stream):
    expected = {
        b'FIELDS': [b'x', b'y', b'z'], b'SIZE': [b'4', b'4', b'4'],
        b'TYPE': [b'F', b'F', b'F'], b'COUNT': [b'1', b'1', b'1'],
        b'DATA': [b'binary'],
    }
    header = {}
    for _ in range(32):
        line = stream.readline(4096).strip()
        if not line or line.startswith(b'#'):
            continue
        key, *values = line.split()
        header[key] = values
        if key == b'DATA':
            break
    if any(header.get(key) != value for key, value in expected.items()):
        raise ValueError('ATD が生成した binary XYZ PCD を指定してください')
    try:
        (value,) = header.get(b'POINTS', [])
        point_count = int(value)
    except ValueError as error:
        raise ValueError('PCD の POINTS が不正です') from error
    start = stream.tell()
    stream.seek(0, 2)
    if point_count <= 0 or stream.tell() - start != XYZ.size * point_count:
        raise ValueError('PCD のファイルサイズが POINTS と一致しません')
    return start, point_count


def _spacing_key(x, y, z):
    scale = 1 / SPACING_RADIUS_M
    return math.floor(x * scale), math.floor(y * scale), math.floor(z * scale)


def _spacing_queries(stream, start, point_count):
    # Sample queries, then look up their neighbors against every map point.
    count = min(point_count, SPACING_SAMPLE_LIMIT)
    sample_indices = sorted(Random(0).sample(range(point_count), count))
    queries = defaultdict(list)
    for query_index, point_index in enumerate(sample_indices):
        stream.seek(start + point_index * XYZ.size)
        x, y, z = XYZ.unpack(stream.read(XYZ.size))
        if not all(map(math.isfinite, (x, y, z))):
            raise ValueError('PCD に有限でない XYZ 座標があります')
        a, b, c = _spacing_key(x, y, z)
        for cell in product(range(a - 1, a + 2), range(b - 1, b + 2), range(c - 1, c + 2)):
            queries[cell].append((query_index, point_index, x, y, z))
    stream.seek(start)
    return queries, [math.inf] * count


def _spacing_report(best_sq):
    # Treat samples without a neighbor in range as right-censored.
    resolved = sorted(math.sqrt(value) for value in best_sq if value <= SPACING_RADIUS_M ** 2)
    p50 = math.ceil(.50 * len(best_sq))
    p90 = math.ceil(.90 * len(best_sq))
    return {
        'sample_count': len(best_sq), 'resolved_count': len(resolved),
        'search_radius_m': SPACING_RADIUS_M,
        'p50': resolved[p50 - 1] if p50 <= len(resolved) else None,
        'p90': resolved[p90 - 1] if p90 <= len(resolved) else None,
    }


def pcd_metrics(path, resolutions):
    """Count occupied CUDA NDT cells and measure local spacing in metres."""
    resolutions = tuple(dict.fromkeys(float(value) for value in resolutions))
    if not resolutions or any(not math.isfinite(value) or value <= 0 for value in resolutions):
        raise ValueError('NDT セル幅には有限の正数を指定してください')
    inverse = [1 / value for value in resolutions]
    if not all(map(math.isfinite, inverse)):
        raise ValueError('NDT セル幅が小さすぎます')
    grids = [Counter() for _ in resolutions]
    with Path(path).open('rb') as stream:
        start, point_count = _read_header(stream)
        queries, best_sq = _spacing_queries(stream, start, point_count)
        offset = 0
        for block in iter(lambda: stream.read(XYZ.size * 16384), b''):
            for index, (x, y, z) in enumerate(XYZ.iter_unpack(block), offset):
                if not all(map(math.isfinite, (x, y, z))):
                    raise ValueError('PCD に有限でない XYZ 座標があります')
                for scale, cells in zip(inverse, grids):
                    scaled = x * scale, y * scale, z * scale
                    if any(not MIN_CELL <= value < MAX_CELL + 1 for value in scaled):
                        raise ValueError('PCD の座標が CUDA NDT のセル範囲外です')
                    cells[(math.floor(scaled[0]), math.floor(scaled[1]), math.floor(scaled[2]))] += 1
                for query, sample, qx, qy, qz in queries.get(_spacing_key(x, y, z), ()):
                    if index != sample:
                        d2 = (x - qx) ** 2 + (y - qy) ** 2 + (z - qz) ** 2
                        best_sq[query] = min(best_sq[query], d2)
            offset += len(block) // XYZ.size
    if offset != point_count:
        raise ValueError('PCD の点数が集計中に変わりました')
    voxels = []
    for resolution, cells in zip(resolutions, grids):
        supported = [count for count in cells.values() if count >= MIN_VOXEL_POINTS]
        voxels.append({
            'resolution_m': resolution, 'occupied_cells': len(cells),
            'cells_with_at_least_six_points': len(supported),
            'fraction_with_at_least_six_points': len(supported) / len(cells),
            'point_fraction_in_cells_with_at_least_six_points': sum(supported) / point_count,
        })
    return {
        'point_count': point_count,
        'nearest_spacing_m': _spacing_report(best_sq),
        'voxels': voxels,
    }
