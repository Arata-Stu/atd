"""Top-down map of NDT adoption by the pre-match vehicle position."""

from bisect import bisect_left
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass, field
from html import escape
import json
import math
from statistics import median


def _odom_bracket(stamps, poses, stamp, max_gap_ns):
    i = bisect_left(stamps, stamp)
    if i < len(stamps) and stamps[i] == stamp:
        return poses[i], poses[i], 0.
    if i == 0 or i == len(stamps) or stamps[i] - stamps[i - 1] > max_gap_ns:
        return None
    t = (stamp - stamps[i - 1]) / (stamps[i] - stamps[i - 1])
    return poses[i - 1], poses[i], t


def _odom_translation(a, b, t):
    return tuple((1 - t) * p + t * q for p, q in zip(a[:3], b[:3]))


def _anchor_orientation(a, b, t):
    left_norm, right_norm = math.hypot(*a[3:]), math.hypot(*b[3:])
    if not (.99 <= left_norm <= 1.01 and .99 <= right_norm <= 1.01):
        raise ValueError('保存済みオドメトリの四元数が不正です')
    left = tuple(q / left_norm for q in a[3:])
    right = tuple(q / right_norm for q in b[3:])
    dot = sum(p * q for p, q in zip(left, right))
    if dot < 0:
        right, dot = tuple(-q for q in right), -dot
    if dot >= 1 - 1e-12:
        orientation = tuple((1 - t) * p + t * q for p, q in zip(left, right))
    else:
        angle = math.acos(dot)
        a_weight = math.sin((1 - t) * angle) / math.sin(angle)
        b_weight = math.sin(t * angle) / math.sin(angle)
        orientation = tuple(a_weight * p + b_weight * q for p, q in zip(left, right))
    return orientation


def reconstruct_prior_xy(stamps, poses, anchor_stamp, settings):
    """Recover old TUM replays using the same 3D anchor and translation interpolation."""
    max_gap_ns = round(settings['max_odom_gap_s'] * 1e9)
    bracket = _odom_bracket(stamps, poses, anchor_stamp, max_gap_ns)
    if bracket is None:
        raise ValueError('保存済みオドメトリから replay の開始姿勢を補間できません')
    origin = _odom_translation(*bracket)
    orientation = _anchor_orientation(*bracket)
    length = math.hypot(*orientation)
    x, y, z, w = (q / length for q in orientation)
    # Columns of R_odom_from_base are the rows of its inverse.
    row_x = 1 - 2 * (y*y + z*z), 2 * (x*y + z*w), 2 * (x*z - y*w)
    row_y = 2 * (x*y - z*w), 1 - 2 * (x*x + z*z), 2 * (y*z + x*w)
    c, s = math.cos(settings['initial_yaw']), math.sin(settings['initial_yaw'])

    def position_at(stamp):
        bracket = _odom_bracket(stamps, poses, stamp, max_gap_ns)
        if bracket is None:
            return None
        position = _odom_translation(*bracket)
        offset = tuple(p - q for p, q in zip(position, origin))
        u, v = (sum(p * q for p, q in zip(offset, row)) for row in (row_x, row_y))
        return settings['initial_x'] + c*u - s*v, settings['initial_y'] + s*u + c*v

    return position_at


@dataclass
class Cell:
    statuses: Counter = field(default_factory=Counter)
    geometry: list[float] = field(default_factory=list)

    @property
    def fraction(self):
        return self.statuses['accepted'] / self.statuses.total()


def collect_cells(frames, size, recover=None):
    cells = defaultdict(Cell)
    unassigned = Counter()
    for frame in frames.values():
        if 'solve_ms' not in frame.timings:
            unassigned['unattempted'] += 1
            continue
        xy = frame.prior_xy
        if xy is None and recover is not None:
            xy = recover(frame.identity[1])
        if xy is None:
            unassigned['missing_prior'] += 1
            continue
        cell = cells[tuple(math.floor(value / size) for value in xy)]
        cell.statuses[frame.status] += 1
        if 'geometry_ratio' in frame.quality:
            cell.geometry.append(frame.quality['geometry_ratio'])
    return cells, unassigned


def _color(fraction):
    low, mid, high = (232, 92, 83), (244, 205, 118), (70, 200, 158)
    a, b, t = (low, mid, 2 * fraction) if fraction < .5 else (mid, high, 2 * fraction - 1)
    return '#' + ''.join(f'{round(x + t * (y - x)):02x}' for x, y in zip(a, b))


def _svg(map_xy, panels, size):
    map_x, map_y = zip(*map_xy)
    keys = [key for cells, _ in panels.values() for key in cells]
    lo_x = min(min(map_x), min(x * size for x, _ in keys))
    hi_x = max(max(map_x), max((x + 1) * size for x, _ in keys))
    lo_y = min(min(map_y), min(y * size for _, y in keys))
    hi_y = max(max(map_y), max((y + 1) * size for _, y in keys))
    width, height = 720, 535
    scale = min((width - 32) / (hi_x - lo_x), (height - 36) / (hi_y - lo_y))
    x0 = (width - (hi_x - lo_x) * scale) / 2
    y0 = 22 + (height - (hi_y - lo_y) * scale) / 2

    def project(x, y):
        return x0 + (x - lo_x) * scale, y0 + (hi_y - y) * scale

    pixels = {tuple(round(v) for v in project(x, y)) for x, y in map_xy}
    pcd_path = ''.join(f'M{x},{y}h1.2' for x, y in sorted(pixels))
    full_width = 24 + width * len(panels)
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{full_width}" height="650" '
        f'viewBox="0 0 {full_width} 650" role="img">',
        '<title>D455 NDT 採用率マップ</title>',
        '<rect width="100%" height="100%" fill="#19222b"/>',
        f'<defs><path id="pcd" d="{pcd_path}" stroke="#86929d" opacity=".48" stroke-linecap="round"/></defs>',
        '<g fill="#edf3f7" font-family="sans-serif" font-size="13">',
        f'<text x="24" y="27" font-weight="bold">NDT 採用率 · 照合前オドメトリ位置 · {size:g} m 格子</text>',
    ]
    for i, fraction in enumerate((0., .5, 1.)):
        x = 24 + 99 * i
        parts.append(f'<rect x="{x}" y="42" width="14" height="14" fill="{_color(fraction)}"/>'
                     f'<text x="{x + 20}" y="54">{fraction:.0%} 採用</text>')
    parts.append('<text x="324" y="54">灰色 · PCD の XY 投影　X 右、Y 上</text>')
    for index, (backend, (cells, unassigned)) in enumerate(panels.items()):
        parts.append(f'<g transform="translate({12 + index * width},84)">')
        n = sum(cell.statuses.total() for cell in cells.values())
        parts.append(f'<text x="12" y="0" font-weight="bold">{escape(backend.upper())} · 地図上 {n} 件'
                     f'　未照合 {unassigned["unattempted"]} 件　位置なし {unassigned["missing_prior"]} 件</text>')
        parts.append('<use href="#pcd"/>')
        for (ix, iy), cell in sorted(cells.items()):
            x, y = project(ix * size, (iy + 1) * size)
            w = size * scale
            breakdown = ', '.join(f'{status} {count}' for status, count in sorted(cell.statuses.items()))
            geom = f'{median(cell.geometry):.4g}' if cell.geometry else '欠測'
            label = (f'X {ix * size:.2f}, Y {iy * size:.2f} m | '
                     f'採用 {cell.statuses["accepted"]}/{cell.statuses.total()} | {breakdown} | geometry_ratio {geom}')
            parts.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{w:.2f}" '
                         f'fill="{_color(cell.fraction)}" fill-opacity=".83" stroke="#19222b" stroke-width=".6">'
                         f'<title>{escape(label)}</title></rect>')
        bar_length = 10 ** math.floor(math.log10(max(hi_x - lo_x, hi_y - lo_y) / 4))
        parts.append(f'<path d="M24,552h{bar_length * scale:.2f}" stroke="#edf3f7" stroke-width="2"/>'
                     f'<text x="24" y="548">{bar_length:g} m</text></g>')
    return '\n'.join((*parts, '</g></svg>\n'))


def write_map_report(directory, map_xy, panels, size):
    if not map_xy or not any(cells for cells, _ in panels.values()):
        raise ValueError('NDT 採否マップに使える点群または照合前の位置がありません')
    svg_path = directory / 'localization_map.svg'
    csv_path = directory / 'localization_cells.csv'
    svg_path.write_text(_svg(map_xy, panels, size), encoding='utf-8')
    with csv_path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('backend', 'min_x_m', 'min_y_m', 'cell_size_m', 'attempted', 'accepted',
                         'accepted_fraction', 'geometry_ratio_p50', 'geometry_missing', 'status_counts'))
        for backend, (cells, _) in panels.items():
            for (ix, iy), cell in sorted(cells.items()):
                attempted = cell.statuses.total()
                writer.writerow((backend, ix * size, iy * size, size, attempted, cell.statuses['accepted'],
                                 cell.fraction, median(cell.geometry) if cell.geometry else '',
                                 attempted - len(cell.geometry), json.dumps(cell.statuses, sort_keys=True)))
    return svg_path, csv_path
