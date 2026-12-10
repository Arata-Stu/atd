"""Generate ground-constrained stereo odometry for vehicle calibration."""
from argparse import ArgumentParser
from functools import partial
from importlib.util import module_from_spec, spec_from_file_location
from inspect import signature
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from .planar_vo import project_tum


PACKAGE = 'isaac_mapping_ros'
CUVSLAM_PACKAGE = 'isaac_ros_cuvslam'
ODOM_POSES = 'odom_poses.tum'
ODOMETRY_OPTIONS = {'ground_constraint': True, 'slam': False}
VO_TRACKER_OPTIONS = ('cfg_denoising', 'cfg_max_frame_delta_s', 'cfg_multicam_mode',
                      'border_top', 'border_bottom', 'border_left', 'border_right')


class UnsupportedMappingAPI(RuntimeError):
    """The installed NVIDIA helper differs from the expected API."""


def _load_official():
    try:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory

        script = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE / 'create_map_offline.py'
        config = Path(get_package_share_directory(PACKAGE)) / 'configs/map_creation_config.yaml'
        if not script.is_file() or not config.is_file():
            raise UnsupportedMappingAPI(f'NVIDIA の地図作成スクリプトまたは設定が見つかりません: {script}, {config}')
        spec = spec_from_file_location('_atd_nvidia_create_map_offline', script)
        if spec is None or spec.loader is None:
            raise UnsupportedMappingAPI(f'NVIDIA スクリプトを読み込めません: {script}')
        module = module_from_spec(spec)
        # NVIDIA installs its Python imports alongside the executable.
        sys.path.insert(0, str(script.parent))
        try:
            spec.loader.exec_module(module)
        finally:
            sys.path.remove(str(script.parent))
    except (ImportError, LookupError, OSError) as error:
        raise UnsupportedMappingAPI(f'NVIDIA の {PACKAGE} を読み込めません: {error}') from error
    return module, config


def _operation(module, name, *args, **kwargs):
    function = getattr(module, name, None)
    try:
        signature(function).bind(*args, **kwargs)
    except (TypeError, ValueError) as error:
        raise UnsupportedMappingAPI(f'NVIDIA の create_map_offline.py の {name} に対応していません: {error}') from error
    return partial(function, *args, **kwargs)


def _run_tracker(command, library_dir, log_path):
    env = os.environ.copy()
    library_path = env.get('LD_LIBRARY_PATH')
    env['LD_LIBRARY_PATH'] = f'{library_path}:{library_dir}' if library_path else str(library_dir)
    print('cuVSLAM ステレオ VO を開始: ' + shlex.join(command), flush=True)
    with log_path.open('w', encoding='utf-8') as log, subprocess.Popen(
            command, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding='utf-8', errors='replace') as process:
        for line in process.stdout:
            log.write(line)
            log.flush()
            print(line, end='', flush=True)
        status = process.wait()
    if status:
        raise subprocess.CalledProcessError(status, command)


def generate(bag, output, camera_config, base_frame):
    official, config_path = _load_official()
    source_duration = _operation(official, 'get_rosbag_duration', bag)
    load_config = _operation(official, 'load_map_creation_config', config_path, {})
    library_dir = _operation(official, 'get_isaac_ros_cuvslam_package_path')() / 'lib'
    map_config = load_config()
    tracker_config = map_config.get('cuvslam') if isinstance(map_config, dict) else None
    if not isinstance(tracker_config, dict) or not tracker_config:
        raise UnsupportedMappingAPI('NVIDIA の cuVSLAM 設定を読み込めません')
    tracking_flags = [f'--{key}={str(tracker_config[key]).lower()}' for key in VO_TRACKER_OPTIONS
                      if key in tracker_config and tracker_config[key] is not None]
    duration = source_duration()
    logs = output / 'logs'
    with TemporaryDirectory(prefix='.vo-work-', dir=output) as directory:
        scratch = Path(directory)
        edex, raw, poses = (scratch / name for name in ('edex', 'raw', 'poses'))
        extract = _operation(official, 'generate_edex_from_rosbag', bag, edex, '.jpg', logs, 'tail',
                             timeout=math.ceil(duration * 5), camera_topic_config=camera_config,
                             base_link_name=base_frame, use_raw_image=False)
        prepare = _operation(official, 'prepare_cuvslam_edex_dataset', edex_path=edex)
        convert = _operation(official, 'convert_cuvslam_pose_outputs_for_opencv_edex', raw)

        for folder in (edex, raw, poses, logs):
            folder.mkdir()
        started = time.monotonic()
        extract()
        launcher_edex = prepare()
        extraction_seconds = time.monotonic() - started
        print(f'NVIDIA の EDEX 抽出完了（{extraction_seconds:.1f} 秒）', flush=True)

        odom = raw / ODOM_POSES
        command = ['ros2', 'run', CUVSLAM_PACKAGE, 'cuvslam_api_launcher', f'--dataset={launcher_edex}',
                   *tracking_flags, '--cfg_enable_slam=false', '--cfg_enable_export=false',
                   '--cfg_odom_mode=0', '--cfg_horizontal=true', '--ignore_tracking_errors=false',
                   '--ros_frame_conversion=true', '--print_format=tum', f'--print_odom_poses={odom}']
        started = time.monotonic()
        _run_tracker(command, library_dir, logs / 'run_cuvslam_api_launcher.log')
        tracking_seconds = time.monotonic() - started
        print(f'NVIDIA の cuVSLAM VO 追跡完了（{tracking_seconds:.1f} 秒）', flush=True)
        if odom.is_symlink() or not odom.is_file() or not odom.stat().st_size:
            raise ValueError('NVIDIA の出力に非空の odom_poses.tum がありません')

        started = time.monotonic()
        convert()
        count = project_tum(odom, poses / ODOM_POSES)
        projection_seconds = time.monotonic() - started
        print(f'VO の平面拘束完了（{count} 姿勢、{projection_seconds:.1f} 秒）', flush=True)
        timings = [
            {'label': 'ステレオ画像の抽出', 'seconds': extraction_seconds},
            {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': tracking_seconds},
            {'label': 'VO 軌跡の平面拘束', 'seconds': projection_seconds},
        ]
        for name, value in (('timings.json', timings), ('odometry_options.json', ODOMETRY_OPTIONS)):
            sidecar = scratch / name
            sidecar.write_text(json.dumps(value, ensure_ascii=False) + '\n', encoding='utf-8')
            sidecar.rename(output / name)
        poses.rename(output / 'poses')


def main(argv=None):
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--camera-config', type=Path, required=True)
    parser.add_argument('--base-frame', choices=('base_link',), default='base_link')
    parser.add_argument('--vo-only', action='store_true', required=True, help='車両校正用の平面拘束付き VO を生成')
    args = parser.parse_args(argv)
    if not all(path.is_absolute() for path in (args.bag, args.output, args.camera_config)):
        parser.error('bag、output、camera-config は絶対パスで指定してください')
    if not args.bag.is_dir() or not args.camera_config.is_file():
        parser.error('bag ディレクトリとカメラの設定ファイルを指定してください')
    if args.output.is_symlink() or not args.output.is_dir() or any(args.output.iterdir()):
        parser.error('output には作成済みの空ディレクトリを指定してください')
    try:
        generate(args.bag, args.output, args.camera_config, args.base_frame)
    except (LookupError, OSError, RuntimeError, ValueError, subprocess.SubprocessError, SystemExit) as error:
        print(f'平面拘束付き VO の生成に失敗しました: {error}', file=sys.stderr, flush=True)
        return 1
    return 0
