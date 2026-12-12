#!/usr/bin/env bash
# Notebook または Jetson の ROS 環境で、同じ D455 bag の NDT バックエンドを比較する。
set -euo pipefail

root="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "$root/scripts/lib/detect_host.sh"

if [[ "${1:-}" = --help || "${1:-}" = -h || ( "${1:-}" = --pcd-report && -f "${2:-}" ) ]]; then
    export PYTHONPATH="$root/ros2_ws/src/atd_localization${PYTHONPATH:+:$PYTHONPATH}"
    exec python3 -m atd_localization.ndt_replay "$@"
fi

dry_run=false
if [[ "${1:-}" = --dry-run ]]; then dry_run=true; shift; fi
host="$(detect_atd_host)"
command=(ros2 run atd_localization replay_ndt "$@")
if ! "$dry_run" && [[ "$(uname -s)/$(uname -m)" != Linux/x86_64 && "$host" != jetson ]]; then
    printf 'atd replay ndt: Linux Notebook または Jetson の ATD コンテナで実行してください。\n' >&2
    exit 1
fi
if atd_in_container; then
    shell_entry="$root/docker/scripts/atd-shell.sh"
    if "$dry_run"; then
        printf '[dry-run]'
        printf ' %q' "$shell_entry" "${command[@]}"
        printf '\n'
        exit 0
    fi
    exec "$shell_entry" "${command[@]}"
fi

source "$root/scripts/lib/container.sh"
atd_container_exec "$root" "$host" "$dry_run" "${command[@]}"
