#!/usr/bin/env bash
# Jetson ホストと Docker で同じソースを専用 venv に入れる。
set -euo pipefail
task_docker_dir="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "${task_docker_dir}/jetson-stats.env"
task_uv="${1:?uv の絶対パスを指定してください}"
task_source="$(mktemp -d)"
trap 'rm -rf -- "$task_source"' EXIT
git -C "$task_source" init -q
git -C "$task_source" fetch --depth 1 https://github.com/rbonghi/jetson_stats.git "$JETSON_STATS_REF"
git -C "$task_source" checkout -q --detach FETCH_HEAD
test "$(git -C "$task_source" rev-parse HEAD)" = "$JETSON_STATS_REF"
git -C "$task_source" apply "${task_docker_dir}/patches/jetson-stats-${JETSON_STATS_VERSION}-library-probe.patch"

task_venv=/opt/atd/jtop
if [[ ! -x "$task_venv/bin/python" ]]; then
    "$task_uv" venv --python /usr/bin/python3 "$task_venv"
fi
"$task_uv" pip install --python "$task_venv/bin/python" --reinstall-package jetson-stats "$task_source"
test "$("$task_venv/bin/python" -I -c 'import jtop; print(jtop.__version__)')" = "$JETSON_STATS_VERSION"
