#!/usr/bin/env bash
# ホストでは既存診断、コンテナでは現在の環境とマウント中の設定・成果物を確認する。
set -euo pipefail

usage() {
    cat <<'EOF'
使い方: atd setup-status [--host notebook|pc|jetson]
        atd setup-status [--map MAP_ID]
        atd setup-status [--vehicle-profile PATH] [--auto-calibration-path PATH] [--feedforward-path PATH]

この端末のセットアップ進捗と次の作業を表示します。
ホストでは Docker 診断を保存し、稼働中の ATD コンテナでも確認します。
Docker 内ではマウント中のデータと既定の設定を使います。
Notebook で --map を指定すると、その地図と元 bag の進捗を表示します。
Jetson の bringup で設定ファイルを変更した場合は、同じコンテナ内の絶対パスを指定してください。
EOF
}

project="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "$project/scripts/lib/detect_host.sh"
host=''
map_id=''
vehicle_profile='' auto_calibration_path='' feedforward_path=''
container_options=()
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --host)
            [[ $# -ge 2 && -n "${2:-}" ]] || { usage >&2; exit 2; }
            host="$2"; shift 2 ;;
        --map)
            [[ "${2:-}" =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,95}$ ]] || { printf 'エラー: --map に有効な地図 ID を指定してください。\n' >&2; exit 2; }
            map_id="$2"; container_options+=("$1" "$2"); shift 2 ;;
        --vehicle-profile|--auto-calibration-path|--feedforward-path)
            [[ "${2:-}" = /* ]] || { printf 'エラー: %s にはコンテナ内の絶対パスを指定してください。\n' "$1" >&2; exit 2; }
            case "$1" in
                --vehicle-profile) vehicle_profile="$2" ;;
                --auto-calibration-path) auto_calibration_path="$2" ;;
                --feedforward-path) feedforward_path="$2" ;;
            esac
            container_options+=("$1" "$2"); shift 2 ;;
        *) usage >&2; exit 2 ;;
    esac
done
detected="$(detect_atd_host)"
inside=false
if atd_in_container; then
    inside=true
    if [[ "${ATD_SERIAL_ACCESS:-}" = 1 ]]; then detected=jetson; fi
fi
if [[ -z "$host" ]]; then host="$detected"; fi
case "$host" in
    pc|notebook) host=pc; device=Notebook ;;
    jetson) device=Jetson ;;
    *) usage >&2; exit 2 ;;
esac
if [[ "$host" != pc && -n "$map_id" ]]; then
    printf 'エラー: --map は Notebook 専用です。\n' >&2
    exit 2
fi
if [[ "$host" != jetson && -n "${vehicle_profile}${auto_calibration_path}${feedforward_path}" ]]; then
    printf 'エラー: 車両設定のパスは Jetson 専用です。\n' >&2
    exit 2
fi

if ! "$inside"; then
    printf '%s ホストのセットアップ\n' "$device"
    if diagnostics="$(bash "$project/scripts/tools/docker.sh" --host "$host" --check 2>&1)"; then
        printf '[確認済み] ホスト診断の対象項目に失敗はありません。\n'
    else
        printf '[要確認] ホスト診断の詳細は atd docker --latest で確認できます。\n'
        printf '%s\n' "$diagnostics" | sed -n '/^\[FAIL\]/p; /^エラー:/p'
    fi
    container="atd_${host}_dev"
    if ! command -v docker >/dev/null || [[ "$(docker container inspect --format '{{.State.Running}}' "$container" 2>/dev/null)" != true ]]; then
        printf '[未確認] %s Docker の設定と成果物。ホストの準備後に atd dev で起動し、atd setup-status を実行してください。\n' "$device"
        exit 0
    fi
    source "$project/scripts/lib/container.sh"
    atd_container_exec "$project" "$host" false /workspaces/atd/scripts/tools/setup-status.sh --host "$host" \
        ${container_options[@]+"${container_options[@]}"}
    exit
fi

printf '%s Docker のセットアップ\n' "$device"
if [[ "${ATD_RUNTIME_API:-}" != 1 ]]; then
    printf '[未確認] ATD の開発コンテナを確認できません。対象ホストで atd dev を実行してください。\n'
    exit 1
fi
if [[ "$host" != "$detected" ]]; then
    printf '[未確認] このコンテナの対象ホストは %s です。%s の設定はそのホスト上で確認してください。\n' "$detected" "$device" >&2
    exit 1
fi
source "$project/scripts/lib/runtime.sh"
ready_file="${ATD_DDS_CONFIG_DIR:-/etc/atd}/runtime.ready"
revision="$(atd_runtime_revision "$project")"
if [[ -r "$ready_file" && "${ATD_RUNTIME_REV:-}" = "$revision" && "$(<"$ready_file")" = "$revision" ]]; then
    printf '[確認済み] コンテナ起動時の初期化が現在の checkout と一致します。\n'
else
    printf '[要確認] コンテナの初期化記録と checkout が一致しません。ホストで atd docker を実行してください。\n'
fi
if [[ "$host" = pc ]]; then
    if command -v atd-web >/dev/null && atd-web check >/dev/null 2>&1; then
        printf '[確認済み] Notebook の Web UI・Python 環境・ROS パッケージを確認しました。\n'
    else
        printf '[要確認] Notebook の Web 環境。atd web check で不足項目を確認してください。\n'
    fi
elif command -v ros2 >/dev/null && ros2 pkg prefix atd_bringup >/dev/null 2>&1; then
    printf '[確認済み] ROS の環境に atd_bringup が登録されています。\n'
else
    printf '[要確認] atd_bringup を参照できません。atd ros2-build --packages-up-to atd_bringup で準備してください。\n'
fi

# 双方の画面で同じ判定を使う。Jetson では colcon 前にも、この checkout の校正定義を読める。
"${ATD_SYSTEM_PYTHON:-/usr/bin/python3}" -I -B - "$project" "$host" "$vehicle_profile" "$auto_calibration_path" "$feedforward_path" "$map_id" <<'PY'
import os
from pathlib import Path
import sys

project = Path(sys.argv[1])
host = sys.argv[2]
try:
    if host == 'pc':
        sys.path.insert(0, str(project))
        from tools.setup_progress.notebook import notebook_progress
        report = notebook_progress(Path(os.environ.get('ATD_WEB_RECORD_ROOT', '/data/record')) / 'rosbags',
                                   Path(os.environ.get('ATD_WEB_RESULT_ROOT', '/data/results')), map_id=sys.argv[6] or None)
    else:
        source = project / 'ros2_ws/src'
        packages = ('atd_web_bridge', 'atd_vehicle_description', 'atd_vehicle_interface', 'atd_control')
        sys.path[:0] = [str(source / package) for package in packages]
        from atd_web_bridge.setup_progress import jetson_checks
        report = jetson_checks(vehicle_profile=sys.argv[3] or None, auto_calibration_path=sys.argv[4] or None,
                               feedforward_path=sys.argv[5] or None)
except (ImportError, OSError) as error:
    sys.exit(f'[未確認] セットアップ情報を読めません。{error}')

labels = {'ready': '完了', 'pending': '要対応', 'unknown': '未確認'}
steps = report['steps']
print(f"保存設定・成果物　{sum(step['state'] == 'ready' for step in steps)} / {len(steps)} 項目完了")
if report.get('detail'):
    print(report['detail'])
next_step = next((step for step in steps if step['state'] != 'ready'), None)
for step in steps:
    print(f"[{labels[step['state']]}] {step['title']}　{step['detail']}")
    if step['state'] != 'ready' and step['action']:
        label = '次の作業' if step is next_step else '手順'
        print(f"  {label}　{step['action']}")
if steps and next_step is None:
    if host == 'pc':
        print('次の作業　Notebook の「データ転送」で、準備した地図を Jetson に送信してください。')
    else:
        print('次の作業　停車中に対象設定で bringup を起動し、「車両設定」で車体 TF が実機に適用されているか確認してください。')
PY
