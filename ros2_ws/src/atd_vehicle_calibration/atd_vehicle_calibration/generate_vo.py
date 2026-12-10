"""Run the NVIDIA stages that produce the continuous stereo odometry."""
from argparse import ArgumentParser
from functools import partial
from importlib.util import module_from_spec, spec_from_file_location
from inspect import signature
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


PACKAGE = 'isaac_mapping_ros'
ODOM_POSES = 'odom_poses.tum'
UNSUPPORTED_EXIT_CODE = 4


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


def generate(bag, output, camera_config, base_frame, slam_max_map_size):
    official, config_path = _load_official()
    source_duration = _operation(official, 'get_rosbag_duration', bag)
    overrides = ['cuvslam.cfg_planar=true', f'cuvslam.cfg_slam_max_map_size={slam_max_map_size}']
    parse_overrides = _operation(official, 'parse_config_overrides', overrides)
    load_config = _operation(official, 'load_map_creation_config', config_path, parse_overrides())
    logs = output / 'logs'
    with TemporaryDirectory(prefix='.vo-work-', dir=output) as directory:
        scratch = Path(directory)
        edex, map_dir, poses = (scratch / name for name in ('edex', 'cuvslam_map', 'poses'))
        extract = _operation(official, 'generate_edex_from_rosbag', bag, edex, '.jpg', logs, 'tail',
                             timeout=0, camera_topic_config=camera_config, base_link_name=base_frame, use_raw_image=False)
        track = _operation(official, 'create_cuvslam_map', edex, map_dir, poses, logs, 'tail',
                           timeout=0, map_config={}, use_raw_image=False, use_cuvslam_opencv_compat=True)
        map_config = load_config()
        slam = map_config.get('cuvslam') if isinstance(map_config, dict) else None
        if (not isinstance(slam, dict) or slam.get('cfg_planar') is not True
                or type(slam.get('cfg_slam_max_map_size')) is not int
                or slam['cfg_slam_max_map_size'] != slam_max_map_size):
            raise UnsupportedMappingAPI('NVIDIA の設定に指定した cuVSLAM の平面拘束・姿勢グラフ上限が反映されません')

        duration = source_duration()
        for folder in (edex, map_dir, poses, logs):
            folder.mkdir()
        started = time.monotonic()
        extract(timeout=math.ceil(duration * 5))
        extraction_seconds = time.monotonic() - started
        print(f'NVIDIA の EDEX 抽出完了（{extraction_seconds:.1f} 秒）', flush=True)

        started = time.monotonic()
        track(timeout=math.ceil(duration * 7), map_config=map_config)
        tracking_seconds = time.monotonic() - started
        print(f'NVIDIA の cuVSLAM 追跡完了（{tracking_seconds:.1f} 秒）', flush=True)
        odom = poses / ODOM_POSES
        if odom.is_symlink() or not odom.is_file() or not odom.stat().st_size:
            raise ValueError('NVIDIA の出力に非空の odom_poses.tum がありません')
        published = output / 'poses'
        published.mkdir()
        odom.rename(published / ODOM_POSES)
        timings = [
            {'label': 'ステレオ画像の抽出', 'seconds': extraction_seconds},
            {'label': 'cuVSLAM 追跡・軌跡出力', 'seconds': tracking_seconds},
        ]
        sidecar = scratch / 'timings.json'
        sidecar.write_text(json.dumps(timings, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')
        sidecar.rename(output / sidecar.name)


def main(argv=None):
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--camera-config', type=Path, required=True)
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--slam-max-map-size', type=int, default=0)
    args = parser.parse_args(argv)
    if not all(path.is_absolute() for path in (args.bag, args.output, args.camera_config)):
        parser.error('bag、output、camera-config は絶対パスで指定してください')
    if not args.bag.is_dir() or not args.camera_config.is_file():
        parser.error('bag ディレクトリとカメラの設定ファイルを指定してください')
    if args.output.is_symlink() or not args.output.is_dir() or any(args.output.iterdir()):
        parser.error('output には作成済みの空ディレクトリを指定してください')
    if args.slam_max_map_size < 0:
        parser.error('slam-max-map-size は 0 以上で指定してください')
    try:
        generate(args.bag, args.output, args.camera_config, args.base_frame, args.slam_max_map_size)
    except UnsupportedMappingAPI as error:
        print(str(error), file=sys.stderr, flush=True)
        return UNSUPPORTED_EXIT_CODE
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError, SystemExit) as error:
        print(f'NVIDIA の連続オドメトリ生成に失敗しました: {error}', file=sys.stderr, flush=True)
        return 1
    return 0
