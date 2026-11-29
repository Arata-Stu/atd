#!/usr/bin/env bash
# setup.sh の jtop 操作から、Jetson ホストでのみ実行する。
set -euo pipefail
task_project_dir="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "${task_project_dir}/scripts/lib/detect_host.sh"
if [[ "$(uname -s)" != Linux || "$(uname -m)" != aarch64 || "$(detect_atd_host)" != jetson ]] || atd_in_container; then
    printf 'jtop のセットアップは Jetson ホストで実行してください。\n' >&2
    exit 1
fi
task_uv="${1:-}"
if [[ "$EUID" != 0 || -z "${SUDO_USER:-}" || "$SUDO_USER" == root ]]; then
    printf '通常ユーザーから ./scripts/setup.sh --action jtop を実行してください。\n' >&2
    exit 1
fi

task_check="${task_project_dir}/docker/scripts/check-jtop.py"
# kart 等の同版サービスは再利用し、旧 ATD の venv を参照する unit は移行する。
task_service_exec="$(systemctl show --property=ExecStart --value jtop.service 2>/dev/null || true)"
if [[ "$task_service_exec" == *'/opt/atd/jtop/'* ]] \
    || ! timeout 15s /usr/bin/python3 -I "$task_check" >/dev/null 2>&1; then
    task_setup_dir="$(mktemp -d)"
    trap 'rm -rf -- "$task_setup_dir"' EXIT
    if [[ "$task_uv" != /* || ! -x "$task_uv" ]]; then
        task_uv=/usr/local/bin/uv
        if [[ ! -x "$task_uv" ]]; then
            source "${task_project_dir}/scripts/setup/uv.sh"
            atd_download_jetson_uv "$task_setup_dir"
            task_uv="$task_setup_dir/uv"
        fi
    fi
    bash "${task_project_dir}/docker/scripts/install-jtop.sh" "$task_uv"
    /usr/bin/python3 -I -m jtop --install-service
    systemctl enable jtop.service
    systemctl restart jtop.service
    # systemd の起動完了後、jtop が初期化して socket を作るまで待つ。
    timeout 15s bash -c 'until [[ -S /run/jtop.sock ]]; do sleep 0.2; done'
    timeout 15s /usr/bin/python3 -I "$task_check"
fi
usermod -aG jtop "$SUDO_USER"
printf '再ログイン後に jtop グループが反映されます。\n'
