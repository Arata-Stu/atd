import json
from pathlib import Path
from unittest.mock import patch

import yaml
import pytest

from atd_control.speed import MAP_DRIVE_MAX_SPEED_MPS
from atd_vehicle_layout import profile
from atd_web_bridge.setup_progress import jetson_checks


def steps(root, **paths):
    report = jetson_checks(root, **paths)
    return {step['id']: step for step in report['steps']}


def test_reports_missing_without_creating_directories(tmp_path):
    status = steps(tmp_path)
    assert set(status) == {'vehicle_tf', 'auto_drive', 'feedforward'}
    assert all(step['state'] == 'pending' and step['action'] and '未配置' in step['detail'] for step in status.values())
    assert not (tmp_path / 'runs').exists()


def test_tf_requires_measured_wheelbase_and_enabled_measured_mount(tmp_path):
    path = tmp_path / 'custom-layout.yaml'
    doc = profile.default_profile()
    doc['dimensions']['wheelbase'] = {'source': 'cad_candidate', 'value_m': .257}
    doc['camera'].update(source='manual', translation_m={'x': .12, 'y': 0, 'z': .06},
                         rotation_rpy_rad={'roll': 0, 'pitch': 0, 'yaw': 0})
    def check():
        profile.save(path, doc)
        return steps(tmp_path, vehicle_profile=path)['vehicle_tf']

    initial = check()
    assert initial['state'] == 'pending' and 'ホイールベース' in initial['detail'] and '有効化' in initial['detail']
    doc['dimensions']['wheelbase']['source'] = 'manual'
    doc['camera']['enabled'] = True
    assert check()['state'] == 'ready'
    path.write_text('version: 1\nversion: 2')
    assert '設定が不正' in steps(tmp_path, vehicle_profile=path)['vehicle_tf']['detail']
    with patch.object(Path, 'stat', side_effect=PermissionError(13, 'Permission denied')):
        assert steps(tmp_path, vehicle_profile=path)['vehicle_tf']['state'] == 'unknown'


@pytest.fixture
def documents():
    auto = dict(schema='atd.auto_drive.v1', brake_level=.2, brake_hold_s=.4,
                steering=[dict(angle_deg=a, servo_us=v) for a, v in ((-15, 1650), (0, 1500), (15, 1300))],
                forward_throttle=[dict(ch2_raw=992, esc_us=1500), dict(ch2_raw=1300, esc_us=1300)])
    table = dict(schema='atd.throttle_feedforward.v1', usable=True, input_unit='m/s', output_unit='sbus_raw_ch2',
                 interpolation='linear', extrapolation='none', direction='increasing', run_id='measured',
                 proposal_sha256='b' * 64, speed_min_mps=.3, speed_max_mps=.9,
                 points=[dict(speed_mps=.3, throttle_raw=1080), dict(speed_mps=.9, throttle_raw=1230)])
    return auto, table


def test_auto_requires_both_actual_files_and_checks_directions(tmp_path, documents):
    auto, table = documents
    auto_path, ff_path = tmp_path / 'custom-auto.yaml', tmp_path / 'chosen-ff.json'
    paths = dict(auto_calibration_path=auto_path, feedforward_path=ff_path)
    auto_path.write_text(yaml.safe_dump(auto))
    status = steps(tmp_path, **paths)
    assert status['auto_drive']['state'] == 'pending' and '照合は未完了' in status['auto_drive']['detail']
    ff_path.write_text('{"usable": false}')
    assert '設定が不正' in steps(tmp_path, **paths)['feedforward']['detail']
    ff_path.write_text(json.dumps(table))
    status = steps(tmp_path, **paths)
    assert status['auto_drive']['state'] == status['feedforward']['state'] == 'ready'
    assert str(auto_path) in status['auto_drive']['detail'] and str(ff_path) in status['feedforward']['detail']
    auto['forward_throttle'].reverse()
    auto['forward_throttle'][0]['ch2_raw'], auto['forward_throttle'][1]['ch2_raw'] = 800, 992
    auto_path.write_text(yaml.safe_dump(auto))
    status = steps(tmp_path, **paths)
    assert status['feedforward']['state'] == 'ready'
    assert status['auto_drive']['state'] == 'pending' and '増減方向' in status['auto_drive']['detail']
    auto_path.write_text('schema: atd.auto_drive.v1')
    assert '設定が不正' in steps(tmp_path, **paths)['auto_drive']['detail']


@pytest.mark.parametrize('direction,raw_start,raw_end,speed_min,speed_max,ff_state,auto_state', [
    ('increasing', 1080, 1230, 2., 4., 'ready', 'ready'),
    ('increasing', 1080, 1230, 10.01, 12., 'pending', 'pending'),
    ('increasing', 1080, 1230, 0., 1., 'pending', 'pending'),  # 速度0の点はFF表の仕様外。
    ('increasing', 1310, 1400, .3, 1., 'ready', 'pending'),  # 実測 raw 上限1300を超える。
    ('decreasing', 790, 720, .3, 1., 'ready', 'pending'),  # 実測 raw 下限800を下回る。
    ('increasing', 1280, 1450, .3, 3., 'ready', 'ready'),  # 低速側の一部だけが共通する。
    ('decreasing', 810, 720, .3, 3., 'ready', 'ready'),
    ('increasing', 1300, 1450, 10., 12., 'ready', 'ready'),  # 共通の端点は有効。
])
def test_checks_overlap_with_available_forward_speed_and_measured_raw(
        tmp_path, documents, direction, raw_start, raw_end, speed_min, speed_max, ff_state, auto_state):
    auto, table = documents
    if direction == 'decreasing':
        auto['forward_throttle'] = [dict(ch2_raw=800, esc_us=1300), dict(ch2_raw=992, esc_us=1500)]
    table.update(direction=direction, speed_min_mps=speed_min, speed_max_mps=speed_max,
                 points=[dict(speed_mps=speed_min, throttle_raw=raw_start), dict(speed_mps=speed_max, throttle_raw=raw_end)])
    auto_path, ff_path = tmp_path / 'auto.yaml', tmp_path / 'ff.json'
    auto_path.write_text(yaml.safe_dump(auto))
    ff_path.write_text(json.dumps(table))
    status = steps(tmp_path, auto_calibration_path=auto_path, feedforward_path=ff_path)
    assert (status['feedforward']['state'], status['auto_drive']['state']) == (ff_state, auto_state)
    if speed_min > MAP_DRIVE_MAX_SPEED_MPS:
        assert '実車の速度上限' in status['feedforward']['detail'] and '実車の上限' in status['auto_drive']['detail']
    if ff_state == 'ready' and auto_state == 'pending':
        assert 'CH2 raw' in status['auto_drive']['detail'] and '重なりません' in status['auto_drive']['detail']


def test_normalized_table_does_not_require_raw_mapping(tmp_path, documents):
    auto, table = documents
    del auto['forward_throttle']
    table.update(schema='atd.throttle_feedforward.v2', output_unit='normalized_throttle')
    for point, throttle in zip(table['points'], [.1, .4], strict=True):
        point['throttle'] = throttle
    path = tmp_path / 'runs/vehicle'
    path.mkdir(parents=True)
    (path / 'auto_drive.yaml').write_text(yaml.safe_dump(auto))
    (path / 'throttle_feedforward.json').write_text(json.dumps(table))
    status = steps(tmp_path)
    assert status['auto_drive']['state'] == status['feedforward']['state'] == 'ready'
    assert '正規化' in status['auto_drive']['detail']
