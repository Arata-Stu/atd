import json
from pathlib import Path
import subprocess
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
    return bag, output, config, ['--bag', str(bag), '--output', str(output), '--camera-config', str(config), '--vo-only']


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
    loaded = {'cuvslam': {'cfg_planar': True, 'cfg_slam_max_map_size': 0, 'cfg_enable_slam': True,
                         'cfg_enable_export': True, 'cfg_sync_slam': True, 'cfg_multicam_mode': 2,
                         'cfg_odom_mode': 1, 'cfg_horizontal': False, 'cfg_denoising': False}}

    def read_duration(path):
        assert path == bag
        return 3.15

    def load_config(path, overrides):
        assert path == sdk_config_path and not overrides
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

    def prepare(edex_path):
        assert (edex_path / 'stereo.edex').is_file()
        calls.append('prepare')
        return edex_path

    def track(command, library_dir, log_path):
        assert command[:4] == ['ros2', 'run', 'isaac_ros_cuvslam', 'cuvslam_api_launcher']
        assert library_dir == output.parent / 'lib'
        assert log_path == output / 'logs/run_cuvslam_api_launcher.log'
        flags = dict(token[2:].split('=', 1) for token in command[4:])
        odom = Path(flags.pop('print_odom_poses'))
        edex = Path(flags.pop('dataset'))
        assert edex.parent == odom.parent.parent
        assert flags == {
            'cfg_enable_slam': 'false', 'cfg_enable_export': 'false', 'cfg_odom_mode': '0',
            'cfg_horizontal': 'true', 'ignore_tracking_errors': 'false', 'ros_frame_conversion': 'true',
            'print_format': 'tum', 'cfg_multicam_mode': '2', 'cfg_denoising': 'false',
        }
        odom.write_text('1790000000.123456789 1 2 3 0 0 0 1\n')
        log_path.write_text('tracked')
        calls.append('track')

    def convert(raw):
        assert (raw / 'odom_poses.tum').is_file()
        (raw / 'odom_poses.tum').write_text('1790000000.123456789 4 5 6 0 0 0 1\n')
        calls.append('convert')

    module = SimpleNamespace(get_rosbag_duration=read_duration, load_map_creation_config=load_config,
                             generate_edex_from_rosbag=extract, prepare_cuvslam_edex_dataset=prepare,
                             convert_cuvslam_pose_outputs_for_opencv_edex=convert,
                             get_isaac_ros_cuvslam_package_path=lambda: output.parent)
    monkeypatch.setattr(generate_vo, '_load_official', lambda: (module, sdk_config_path))
    monkeypatch.setattr(generate_vo, '_run_tracker', track)
    return module, loaded, calls


def test_generate_vo_publishes_only_ground_odometry_logs_and_timings(arguments, sdk, capsys, monkeypatch):
    _, output, _, argv = arguments
    _, _, calls = sdk
    times = iter([10.0, 10.25, 20.0, 22.5, 24.0, 24.25])
    monkeypatch.setattr(generate_vo, 'time', SimpleNamespace(monotonic=lambda: next(times)))
    assert generate_vo.main(argv) == 0
    assert calls == ['extract', 'prepare', 'track', 'convert']
    stamp, *pose = (output / 'poses/odom_poses.tum').read_text().split()
    assert stamp == '1790000000.123456789'
    assert list(map(float, pose)) == [4, 5, 0, 0, 0, 0, 1]
    assert sorted(path.relative_to(output).as_posix() for path in output.rglob('*') if path.is_file()) == [
        'logs/extract_edex.log', 'logs/run_cuvslam_api_launcher.log', 'odometry_options.json',
        'poses/odom_poses.tum', 'timings.json']
    assert json.loads((output / 'odometry_options.json').read_text()) == {'ground_constraint': True, 'slam': False}
    assert json.loads((output / 'timings.json').read_text(encoding='utf-8')) == [
        {'label': 'ステレオ画像の抽出', 'seconds': 0.25},
        {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': 2.5},
        {'label': 'VO 軌跡の平面拘束', 'seconds': 0.25},
    ]
    stdout = capsys.readouterr().out
    assert 'EDEX 抽出完了' in stdout
    assert 'VO 追跡完了' in stdout
    assert '平面拘束完了' in stdout


@pytest.mark.parametrize('unsupported', ['signature', 'config'])
def test_generate_vo_rejects_unsupported_sdk_before_processing(arguments, sdk, capsys, unsupported):
    _, output, _, argv = arguments
    module, loaded, calls = sdk
    if unsupported == 'signature':
        module.prepare_cuvslam_edex_dataset = lambda: None
    else:
        loaded['cuvslam'] = {}
    assert generate_vo.main(argv) == 1
    assert calls == []
    assert not list(output.iterdir())
    assert 'NVIDIA' in capsys.readouterr().err


@pytest.mark.parametrize('failure', ['missing', 'tracker', 'invalid'])
def test_generate_vo_does_not_publish_incomplete_odometry(arguments, sdk, capsys, monkeypatch, failure):
    _, output, _, argv = arguments
    _, _, calls = sdk
    track = generate_vo._run_tracker

    def failed_tracking(command, *args):
        track(command, *args)
        path = Path(next(flag.split('=', 1)[1] for flag in command if flag.startswith('--print_odom_poses=')))
        if failure == 'missing':
            path.unlink()
        elif failure == 'tracker':
            raise subprocess.CalledProcessError(4, command)

    monkeypatch.setattr(generate_vo, '_run_tracker', failed_tracking)
    if failure == 'invalid':
        monkeypatch.setattr(sdk[0], 'convert_cuvslam_pose_outputs_for_opencv_edex',
                            lambda raw: (raw / 'odom_poses.tum').write_text('invalid\n'))
    assert generate_vo.main(argv) == 1
    assert calls == ['extract', 'prepare', 'track']
    assert [path.name for path in output.iterdir()] == ['logs']
    errors = {'missing': '非空の odom_poses.tum', 'tracker': 'non-zero exit status 4', 'invalid': 'TUM 1 行目'}
    assert errors[failure] in capsys.readouterr().err


def test_run_tracker_streams_stdout_and_stderr_to_job_and_file(tmp_path, capsys, monkeypatch):
    monkeypatch.delenv('LD_LIBRARY_PATH', raising=False)
    log = tmp_path / 'tracking.log'
    child_code = ('import os, sys; print(os.environ["LD_LIBRARY_PATH"]); '
                  'print("tracking details", file=sys.stderr); sys.exit(1)')
    with pytest.raises(subprocess.CalledProcessError) as error:
        generate_vo._run_tracker([sys.executable, '-c', child_code], tmp_path, log)
    assert error.value.returncode == 1
    assert sorted(log.read_text().splitlines()) == sorted([str(tmp_path), 'tracking details'])
    assert 'tracking details' in capsys.readouterr().out
