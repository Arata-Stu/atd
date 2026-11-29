#!/usr/bin/env bash
# Isaac ROS workspace-entrypoint.sh から root で source される。
# 上流 entrypoint に errexit はないため、各段階の失敗を明示的に伝える。

_atd_prepare_runtime() {
    local task_runtime_dir task_config_dir task_ready_temp task_image_dir task_python_path task_file
    local task_jtop_gid task_jtop_group task_user
    if [[ "$(id -u)" != 0 ]]; then
        printf 'ATD runtime: コンテナの root 起動処理で実行してください。\n' >&2
        return 1
    fi
    task_runtime_dir="${ATD_RUNTIME_DIR:-/opt/atd}"
    task_config_dir="${ATD_DDS_CONFIG_DIR:-/etc/atd}"
    task_image_dir="${ATD_IMAGE_DIR:-/opt/atd}"
    task_python_path="${ATD_PYTHON_PATH:-/usr/local/bin/atd-python}"
    if [[ "$task_runtime_dir" != /* || "$task_config_dir" != /* \
        || "$task_image_dir" != /* || "$task_python_path" != /* || "${ATD_SHELL_PATH:-/usr/local/bin/atd-shell}" != /* ]]; then
        printf 'ATD runtime: runtime / DDS 設定先は絶対パスを指定してください。\n' >&2
        return 1
    fi
    if ! mkdir -p -- "$task_config_dir"; then return 1; fi
    # 前回の成功記録を残して途中失敗を成功扱いにしない。
    if ! rm -f -- "${task_config_dir}/runtime.ready"; then return 1; fi

    # 固定入口と、build 時にシステムへ導入した依存定義を照合する。
    for task_file in Dockerfile.atd scripts/atd-entrypoint.sh scripts/atd-dispatch.sh \
        dependencies.apt scripts/install-dependencies.sh; do
        if ! cmp -s -- "${task_runtime_dir}/${task_file}" "${task_image_dir}/${task_file}"; then
            printf 'ATD runtime: イメージ内の起動設定が古いか不足しています: %s\n--build で再構築してください。\n' \
                "$task_file" >&2
            return 1
        fi
    done

    if ! command -v uv >/dev/null 2>&1 || [[ "$(uv --version | awk '{print $2}')" != 0.13.8 ]]; then
        printf 'ATD runtime: 固定版 uv 0.13.8 がありません。--build で再構築してください。\n' >&2
        return 1
    fi

    if ! bash "${task_image_dir}/scripts/install-dependencies.sh" --check; then
        printf 'ATD runtime: イメージの apt 依存を確認できません。\n' >&2
        return 1
    fi
    if [[ "${ATD_SERIAL_ACCESS:-0}" == 1 ]]; then
        if ! cmp -s -- "${task_runtime_dir}/jetson-stats.env" "${task_image_dir}/jetson-stats.env" \
            || ! cmp -s -- "${task_runtime_dir}/dependencies.jetson.apt" "${task_image_dir}/dependencies.jetson.apt" \
            || [[ ! -x "${task_image_dir}/jtop/bin/python" ]]; then
            printf 'ATD runtime: jtop のイメージ設定が古いか不足しています。--build で再構築してください。\n' >&2
            return 1
        fi
        if ! bash "${task_image_dir}/scripts/install-dependencies.sh" --check "${task_image_dir}/dependencies.jetson.apt"; then
            return 1
        fi
        task_user="${USERNAME:-admin}"
        if [[ -S /run/jtop.sock ]]; then
            task_jtop_gid="$(stat -c %g /run/jtop.sock)" || return 1
            # 上流の jtop グループ作成が既存 GID と衝突した場合は、その GID のグループを使う。
            if [[ "$task_jtop_gid" != 0 && " $(id -G "$task_user") " != *" $task_jtop_gid "* ]]; then
                task_jtop_group="$(getent group "$task_jtop_gid" | cut -d: -f1)"
                if [[ -z "$task_jtop_group" ]] || ! usermod -aG "$task_jtop_group" "$task_user"; then
                    printf 'ATD runtime: jtop socket のグループ権限を設定できません。\n' >&2
                    return 1
                fi
            fi
        fi
        if ! gosu "$task_user" timeout 15s "${task_image_dir}/jtop/bin/python" -I \
            "${task_image_dir}/scripts/check-jtop.py"; then
            printf 'ATD runtime: jtop の接続を確認できません。ホストのサービスと socket 共有を確認してください。\n' >&2
            return 1
        fi
    fi
    if ! bash "${task_runtime_dir}/scripts/configure-serial-access.sh"; then
        printf 'ATD runtime: USB serial のアクセス設定に失敗しました。\n' >&2
        return 1
    fi
    if ! bash "${task_runtime_dir}/scripts/configure-dds.sh"; then
        printf 'ATD runtime: DDS 設定に失敗しました。\n' >&2
        return 1
    fi
    if [[ ! -r "${task_config_dir}/dds.env.sh" ]]; then
        printf 'ATD runtime: DDS 環境ファイルがありません。\n' >&2
        return 1
    fi
    # source して、後続の gosu / 初回コマンドへ環境を引き継ぐ。
    if ! source "${task_config_dir}/dds.env.sh"; then
        printf 'ATD runtime: DDS 環境を読み込めません。\n' >&2
        return 1
    fi
    # ROS の追加 Python 依存も起動時に同期する。ホストに共有する venv は
    # root 所有にせず、entrypoint が準備した通常ユーザーで作成する。
    if ! gosu "${USERNAME:-admin}" env "ATD_PYTHON_PROJECTS_DIR=${task_runtime_dir}/python" \
        "$task_python_path" ros sync; then
        printf 'ATD runtime: ROS 用 uv 環境の準備に失敗しました。\n' >&2
        return 1
    fi
    task_ready_temp="$(mktemp "${task_config_dir}/.runtime-ready.XXXXXX")" || return 1
    if ! printf '%s\n' "${ATD_RUNTIME_REV:-image}" > "$task_ready_temp" \
        || ! chmod 0644 "$task_ready_temp" \
        || ! mv -f -- "$task_ready_temp" "${task_config_dir}/runtime.ready"; then
        rm -f -- "$task_ready_temp"
        return 1
    fi
    printf 'ATD runtime: 準備完了 (%s)\n' "${ATD_RUNTIME_REV:-image}"
}

_atd_prepare_runtime || exit $?
unset -f _atd_prepare_runtime

# source 元の positional parameters を差し替え、ホストの bashrc を読まない。
# 明示的な別コマンドや引数付き Bash は変更しない。
if [[ $# == 1 && "$1" == /bin/bash ]]; then
    set -- "${ATD_SHELL_PATH:-/usr/local/bin/atd-shell}"
fi
