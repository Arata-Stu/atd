"""Exercise map cell boundaries and nearest spacing with small ATD PCDs."""

from struct import pack

import pytest

from atd_localization.ndt_map_metrics import pcd_metrics


def _write_pcd(path, points):
    header = (
        'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n'
    )
    path.write_bytes(header.encode() + b''.join(pack('<fff', *point) for point in points))


def test_metrics_use_cuda_floor_and_count_cross_cell_neighbors(tmp_path):
    pcd = tmp_path / 'pointcloud_map.pcd'
    _write_pcd(pcd, [(x / 32, 0., 0.) for x in (-7, -6, -5, -4, -3, -2, 0)])

    result = pcd_metrics(pcd, [.125, .25])
    narrow, wide = result['voxels']
    assert result['point_count'] == 7
    assert narrow['occupied_cells'] == 3
    assert narrow['cells_with_at_least_six_points'] == 0
    assert wide['occupied_cells'] == 2
    assert wide['fraction_with_at_least_six_points'] == .5
    assert wide['point_fraction_in_cells_with_at_least_six_points'] == 6 / 7
    assert result['nearest_spacing_m'] == {
        'sample_count': 7, 'resolved_count': 7, 'search_radius_m': .25,
        'p50': .03125, 'p90': .0625,
    }


def test_metrics_keep_isolated_points_in_spacing_percentile(tmp_path):
    pcd = tmp_path / 'pointcloud_map.pcd'
    _write_pcd(pcd, [(-.01, 0., 0.), (0., 0., 0.), (1., 0., 0.)])

    spacing = pcd_metrics(pcd, [.25])['nearest_spacing_m']
    assert spacing['resolved_count'] == 2
    assert spacing['p50'] == pytest.approx(.01)
    assert spacing['p90'] is None
