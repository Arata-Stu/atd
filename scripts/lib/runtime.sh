#!/usr/bin/env bash
# イメージに固定する入力と、起動済みコンテナの検査に使う入力を分ける。
atd_image_revision() { _atd_revision "$1" image "${2:-}"; }
atd_runtime_revision() { _atd_revision "$1" runtime; }

_atd_revision() {
    python3 - "$1" "$2" "${3:-}" <<'PY'
import hashlib
from pathlib import Path
import sys

root = Path(sys.argv[1])
paths = [
    'docker/Dockerfile.atd', 'docker/dependencies.apt', 'docker/dependencies.jetson.apt',
    'docker/scripts/install-dependencies.sh',
    'docker/scripts/atd-entrypoint.sh', 'docker/scripts/atd-dispatch.sh',
    'docker/jetson-stats.env', 'docker/scripts/install-jtop.sh', 'docker/scripts/check-jtop.py',
]
paths.extend(str(path.relative_to(root)) for path in sorted((root / 'docker/patches').glob('*.patch')))
# cuVSLAM のビルド入力だけをイメージの版に含める。通常の ROS・UI 編集で再ビルドしない。
package = Path('ros2_ws/src/atd_localization')
vo = package / 'planar_vo'
builder = Path('scripts/tools/build_planar_vo.sh')
vo_paths = [builder, package / 'src/typed_bag_message.hpp', package / 'src/camera_info_frame.hpp']
vo_paths.extend(package / 'test' / (name + '_test.cpp') for name in
                ('fixed_map', 'ground_constraint', 'gyro_prior', 'gyro_stream', 'planar_alignment', 'planar_pnp'))
vo_paths.extend(path.relative_to(root) for path in sorted((root / vo).glob('*'))
                if path.name in ('CMakeLists.txt', 'LICENSE.cuVSLAM') or path.suffix in ('.cpp', '.hpp', '.cu', '.patch'))
if (root / vo).is_dir() or (root / builder).is_file() or sys.argv[3]:
    paths.extend(map(str, vo_paths))
if sys.argv[2] == 'runtime':
    # 起動時に適用する設定。手動で呼ぶコマンドや用途別 venv は checkout の次回実行で更新する。
    paths.extend([
        'docker/Dockerfile.realsense455', 'docker/dev.dockerargs',
        'docker/scripts/10-atd-runtime.sh', 'docker/scripts/configure-serial-access.sh',
        'docker/scripts/configure-dds.sh', 'docker/middleware_profiles/fastdds.xml',
        'docker/scripts/atd-python.sh', 'docker/scripts/lib/python-environment.sh',
        'docker/python/ros/pyproject.toml', 'docker/python/ros/uv.lock',
        'docker/isaac_ros/build_image_layers.yaml', 'docker/isaac_ros/common-config.sh',
        'docker/isaac_ros/config.yaml',
    ])
digest = hashlib.sha256()
for relative in paths:
    try:
        content = (root / relative).read_bytes()
    except OSError as error:
        sys.exit('エラー: 起動設定を読めません: ' + str(error))
    digest.update(relative.encode() + b'\0' + content + b'\0')
if sys.argv[3]:
    # COPY には起動時の照合用に、revision コメントを付ける前の Dockerfile を渡す。
    # データ、開発用キャッシュ、SSH 登録情報、dockerargs はビルドに渡さない。
    import os
    import tempfile
    context = Path(sys.argv[3])
    docker = root / 'docker'
    def stage(source, relative):
        if source.is_symlink() or not source.resolve().is_relative_to(root.resolve()):
            sys.exit('エラー: Docker 入力に外部ファイルは使えません: ' + str(source))
        target = context / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.is_symlink() or not target.resolve().is_relative_to(context.resolve()):
            sys.exit('エラー: Docker 出力先が不正です: ' + str(target))
        data = source.read_bytes()
        mode = 0o755 if source.stat().st_mode & 0o111 else 0o644
        if target.is_file() and target.read_bytes() == data and target.stat().st_mode & 0o777 == mode:
            return
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
            stream.write(data)
            os.fchmod(stream.fileno(), mode)
        os.replace(stream.name, target)
    for pattern in ('Dockerfile.atd', '.dockerignore', 'dependencies*.apt', 'jetson-stats.env',
                    'patches/*.patch', 'middleware_profiles/fastdds.xml', 'scripts/*.sh',
                    'scripts/*.bashrc', 'scripts/*.py', 'scripts/lib/*.sh', 'scripts/lib/*.cmake',
                    'python/*/pyproject.toml', 'python/*/uv.lock'):
        for source in docker.glob(pattern):
            stage(source, source.relative_to(docker))
    for relative in vo_paths:
        stage(root / relative, Path('cuvslam') / relative)
print(digest.hexdigest())
PY
}
