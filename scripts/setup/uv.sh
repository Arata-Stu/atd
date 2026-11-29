#!/usr/bin/env bash
# Jetson ホストの tools と jtop で同じ固定版を使う。
atd_download_jetson_uv() {
    local task_dir="$1"
    local task_version=0.13.8 task_platform=uv-aarch64-unknown-linux-gnu
    local task_sha256=74f2f5c6024d397481db228db8fc25eed420db192243f88438c118e7e013e585
    local task_archive="$task_dir/$task_platform.tar.gz" task_digest

    printf 'Jetson 用の公式 uv %s を取得します。\n' "$task_version" >&2
    curl --fail --silent --show-error --location --retry 2 \
        "https://github.com/astral-sh/uv/releases/download/$task_version/$task_platform.tar.gz" \
        --output "$task_archive" || return $?
    task_digest="$(sha256sum "$task_archive")" || return $?
    if [[ "${task_digest%% *}" != "$task_sha256" ]]; then
        printf 'uv アーカイブの SHA-256 が一致しません。\n' >&2
        return 1
    fi
    tar -xzf "$task_archive" -C "$task_dir" --strip-components=1 \
        "$task_platform/uv" "$task_platform/uvx"
}
