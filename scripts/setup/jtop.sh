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

task_client=/opt/atd/jtop/bin/python
# kart 等で導入済みの場合も、同版のクライアントと稼働中サービスを再利用できる。
if [[ ! -x "$task_client" ]]; then task_client=/usr/bin/python3; fi
task_check="${task_project_dir}/docker/scripts/check-jtop.py"
if ! timeout 15s "$task_client" -I "$task_check" >/dev/null 2>&1; then
    task_setup_dir="$(mktemp -d)"
    trap 'rm -rf -- "$task_setup_dir"' EXIT
    if [[ "$task_uv" != /* || ! -x "$task_uv" ]]; then
        # Docker と同じ固定版の Jetson 用公式バイナリを一時利用する。
        task_uv_version=0.13.8
        task_uv_platform=uv-aarch64-unknown-linux-gnu
        task_uv_sha256=74f2f5c6024d397481db228db8fc25eed420db192243f88438c118e7e013e585
        task_uv_archive="$task_setup_dir/$task_uv_platform.tar.gz"
        printf 'jtop の導入に使う uv %s を一時取得します。\n' "$task_uv_version"
        curl --fail --silent --show-error --location --retry 2 \
            "https://github.com/astral-sh/uv/releases/download/$task_uv_version/$task_uv_platform.tar.gz" \
            --output "$task_uv_archive"
        printf '%s  %s\n' "$task_uv_sha256" "$task_uv_archive" | sha256sum --check --status \
            || { printf 'uv アーカイブの SHA-256 が一致しません。\n' >&2; exit 1; }
        tar -xzf "$task_uv_archive" -C "$task_setup_dir" "$task_uv_platform/uv"
        task_uv="$task_setup_dir/$task_uv_platform/uv"
    fi
    bash "${task_project_dir}/docker/scripts/install-jtop.sh" "$task_uv"
    getent group jtop >/dev/null || groupadd --system jtop
    task_unit="$task_setup_dir/jtop.service"
    cat > "$task_unit" <<'UNIT'
[Unit]
Description=ATD Jetson statistics (jtop)
After=systemd-modules-load.service

[Service]
Environment=JTOP_SERVICE=True
ExecStart=/opt/atd/jtop/bin/python -I -m jtop --force
Restart=on-failure
RestartSec=10s

[Install]
WantedBy=multi-user.target
UNIT
    install -m 0644 -- "$task_unit" /etc/systemd/system/jtop.service
    systemctl daemon-reload
    systemctl enable jtop.service
    systemctl restart jtop.service
    # systemd の起動完了後、jtop が初期化して socket を作るまで待つ。
    timeout 15s bash -c 'until [[ -S /run/jtop.sock ]]; do sleep 0.2; done'
    timeout 15s /opt/atd/jtop/bin/python -I "$task_check"
fi
usermod -aG jtop "$SUDO_USER"
printf '再ログイン後に jtop グループが反映されます。\n'
