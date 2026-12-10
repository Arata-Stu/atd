import json
import sys
from types import ModuleType, SimpleNamespace

import pytest

from atd_vehicle_calibration import generate_vo


@pytest.fixture
def arguments(tmp_path):
    bag, output, config = (tmp_path / name for name in ('bag', 'nvidia', 'camera_topics.json'))
    bag.mkdir()
    output.mkdir()
    config.write_text('{}')
    return bag, output, config, ['--bag', str(bag), '--output', str(output), '--camera-config', str(config)]


def test_load_official_uses_ament_prefix_and_installed_sibling_imports(tmp_path, monkeypatch):
    package = generate_vo.PACKAGE
    installed = tmp_path / 'lib' / package
    installed.mkdir(parents=True)
    (installed / 'atd_test_nvidia_helper.py').write_text('value = 42\n')
    (installed / 'create_map_offline.py').write_text('from atd_test_nvidia_helper import value\n')
    share = tmp_path / 'share' / package
    config = share / 'configs/map_creation_config.yaml'
    config.parent.mkdir(parents=True)
    config.touch()
    ament = ModuleType('ament_index_python.packages')
    ament.get_package_prefix = lambda name: str(tmp_path) if name == package else None
    ament.get_package_share_directory = lambda name: str(share) if name == package else None
    monkeypatch.setitem(sys.modules, ament.__name__, ament)
    try:
        module, config_path = generate_vo._load_official()
    finally:
        sys.modules.pop('atd_test_nvidia_helper', None)
    assert module.value == 42
    assert config_path == config
    assert str(installed) not in sys.path


@pytest.fixture
def sdk(arguments, monkeypatch):
    bag, output, camera_config, _ = arguments
    sdk_config_path = output.parent / 'map_creation_config.yaml'
    calls = []
    loaded = {'cuvslam': {'cfg_planar': True, 'cfg_slam_max_map_size': 0, 'cfg_enable_slam': True}}

    def read_duration(path):
        assert path == bag
        return 3.15

    def parse_overrides(overrides):
        assert overrides == ['cuvslam.cfg_planar=true', 'cuvslam.cfg_slam_max_map_size=0']
        return {'cuvslam': {'cfg_planar': True, 'cfg_slam_max_map_size': 0}}

    def load_config(path, overrides):
        assert path == sdk_config_path
        assert overrides == {'cuvslam': {'cfg_planar': True, 'cfg_slam_max_map_size': 0}}
        return loaded

    def extract(bag_path, edex, extension, logs, print_mode, timeout, camera_topic_config, base_link_name, use_raw_image):
        assert bag_path == bag
        assert edex.name == 'edex' and edex.is_dir() and edex.parent.parent == output
        assert logs == output / 'logs' and logs.is_dir()
        assert (extension, print_mode, timeout, camera_topic_config, base_link_name, use_raw_image) == (
            '.jpg', 'tail', 16, camera_config, 'base_link', False)
        (edex / 'stereo.edex').touch()
        (logs / 'extract_edex.log').write_text('extracted')
        calls.append('extract')

    def track(edex, map_dir, poses, logs, print_mode, timeout, map_config, use_raw_image, use_cuvslam_opencv_compat):
        assert (edex / 'stereo.edex').is_file()
        assert poses.parent == map_dir.parent == edex.parent
        assert poses.is_dir() and map_dir.is_dir()
        assert logs == output / 'logs' and logs.is_dir()
        assert (print_mode, timeout, use_raw_image, use_cuvslam_opencv_compat) == ('tail', 23, False, True)
        assert map_config is loaded
        (poses / 'odom_poses.tum').write_text('0 0 0 0 0 0 0 1\n')
        (poses / 'slam_poses.tum').touch()
        (map_dir / 'data.mdb').touch()
        (logs / 'run_cuvslam_api_launcher.log').write_text('tracked')
        calls.append('track')

    module = SimpleNamespace(get_rosbag_duration=read_duration, parse_config_overrides=parse_overrides,
                             load_map_creation_config=load_config, generate_edex_from_rosbag=extract,
                             create_cuvslam_map=track)
    monkeypatch.setattr(generate_vo, '_load_official', lambda: (module, sdk_config_path))
    return module, loaded, calls


def test_generate_vo_publishes_odometry_logs_and_timings(arguments, sdk, capsys, monkeypatch):
    _, output, _, argv = arguments
    _, _, calls = sdk
    times = iter([10.0, 10.25, 20.0, 22.5])
    monkeypatch.setattr(generate_vo, 'time', SimpleNamespace(monotonic=lambda: next(times)))
    assert generate_vo.main(argv) == 0
    assert calls == ['extract', 'track']
    assert (output / 'poses/odom_poses.tum').read_text() == '0 0 0 0 0 0 0 1\n'
    assert sorted(path.relative_to(output).as_posix() for path in output.rglob('*') if path.is_file()) == [
        'logs/extract_edex.log', 'logs/run_cuvslam_api_launcher.log', 'poses/odom_poses.tum', 'timings.json']
    assert sorted(path.name for path in output.iterdir()) == ['logs', 'poses', 'timings.json']
    assert json.loads((output / 'timings.json').read_text(encoding='utf-8')) == [
        {'label': 'ステレオ画像の抽出', 'seconds': 0.25},
        {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': 2.5},
    ]
    stdout = capsys.readouterr().out
    assert 'EDEX 抽出完了' in stdout
    assert 'cuVSLAM 追跡完了' in stdout


@pytest.mark.parametrize('unsupported', ['signature', 'overrides'])
def test_generate_vo_rejects_unsupported_sdk_before_processing(arguments, sdk, capsys, unsupported):
    _, output, _, argv = arguments
    module, loaded, calls = sdk
    if unsupported == 'signature':
        module.create_cuvslam_map = lambda edex: None
    else:
        loaded['cuvslam']['cfg_planar'] = False
    assert generate_vo.main(argv) == 4
    assert calls == []
    assert not list(output.iterdir())
    assert 'NVIDIA' in capsys.readouterr().err


def test_generate_vo_missing_odometry_fails_after_processing(arguments, sdk, capsys):
    _, output, _, argv = arguments
    module, _, calls = sdk
    complete_tracking = module.create_cuvslam_map

    def tracking_without_odometry(*args, **kwargs):
        complete_tracking(*args, **kwargs)
        (args[2] / 'odom_poses.tum').unlink()

    module.create_cuvslam_map = tracking_without_odometry
    assert generate_vo.main(argv) == 1
    assert calls == ['extract', 'track']
    assert [path.name for path in output.iterdir()] == ['logs']
    assert '非空の odom_poses.tum' in capsys.readouterr().err


def test_generate_vo_does_not_report_sdk_unsupported_after_extraction(arguments, sdk):
    _, output, _, argv = arguments
    module, _, calls = sdk

    def failed_tracking(*args, **kwargs):
        raise SystemExit(4)

    module.create_cuvslam_map = failed_tracking
    assert generate_vo.main(argv) == 1
    assert calls == ['extract']
    assert [path.name for path in output.iterdir()] == ['logs']
