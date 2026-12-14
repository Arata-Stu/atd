#!/usr/bin/env bash
# ROS workspace の build 処理。Python 環境の共通関数を使い、colcon はここで実行する。
set -euo pipefail

usage() {
    cat <<'EOF'
使い方: atd-build [--full] [--package-workers N | --jobs N] [colcon build の引数...]

例: atd-build
    atd-build --full --packages-up-to atd_localization
    atd-build --packages-up-to atd_web_bridge
    atd-build --package-workers 8
    atd-build --jobs 4 --packages-up-to atd_web_bridge
    atd-build --packages-select atd_teleop --cmake-args -DCMAKE_BUILD_TYPE=Debug

ROS 用 Python・CMake interpreter と workspace の src を使います。
--symlink-install と CMAKE_BUILD_TYPE=Release が既定です。ビルド型は --cmake-args で上書きできます。
Jetson は車載用（点群取得・bag 再生・Gazebo・テストを省略）、--jobs 2 が既定です。
--full で上記を含めてビルドします。Notebook は従来どおりです。
--cmake-args の ATD_BUILD_OFFLINE_TOOLS と BUILD_TESTING は個別に上書きできます。
--package-workers N は最大 N パッケージを並列処理し、各 CMake ビルドを 1 ジョブに制限します。
--jobs N はパッケージを順次処理し、各 CMake ビルドの並列ジョブを N に制限します。
この2つのオプションおよび colcon の --executor / --parallel-workers は組み合わせられません。
通常のコンテナユーザーから実行してください。
EOF
}
fail() { printf 'ATD Build: %s\n' "$*" >&2; exit 1; }

if [[ "${1:-}" = --help || "${1:-}" = -h ]]; then usage; exit 0; fi
if [[ "${1:-}" = -- ]]; then shift; fi
task_script_dir="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$task_script_dir/lib/python-environment.sh"

atd_python_context ros
task_build=("$task_venv/bin/python" /usr/bin/colcon build)
task_cmake_defaults=("-DPython3_EXECUTABLE=${task_venv}/bin/python")
# checkout と workspace が同じ場所でも、編集元と src/atd/ を二重探索しない。
task_has_base_paths=false
task_has_symlink=false
task_has_build_type=false
task_full=false
task_ndt=false
task_offline_explicit=false
for task_arg in "$@"; do
    case "$task_arg" in
        --full) task_full=true ;;
        --base-paths|--base-paths=*) task_has_base_paths=true ;;
        --symlink-install) task_has_symlink=true ;;
    esac
    task_cmake_value="${task_arg#--cmake-args=}"
    task_cmake_value="${task_cmake_value#"${task_cmake_value%%[![:space:]]*}"}"
    case "$task_cmake_value" in
        -DCMAKE_BUILD_TYPE=*|-DCMAKE_BUILD_TYPE:*=*|CMAKE_BUILD_TYPE=*|CMAKE_BUILD_TYPE:*=*)
            task_has_build_type=true ;;
        -DATD_BUILD_OFFLINE_TOOLS=*|-DATD_BUILD_OFFLINE_TOOLS:*=*) task_offline_explicit=true ;;
        -DATD_ENABLE_CUDA_NDT=*|-DATD_ENABLE_CUDA_NDT:*=*)
            case "${task_cmake_value#*=}" in [Oo][Nn]|1|[Tt][Rr][Uu][Ee]|[Yy][Ee][Ss]) task_ndt=true ;; esac ;;
        -DATD_CUNDT_LIBRARY=*|-DATD_CUNDT_LIBRARY:*=*|-DATD_CUNDT_INCLUDE_DIR=*|-DATD_CUNDT_INCLUDE_DIR:*=*)
            if [[ -n "${task_cmake_value#*=}" ]]; then task_ndt=true; fi ;;
    esac
done
if ! $task_has_base_paths; then task_build+=(--base-paths "${task_workspace}/src"); fi
if ! $task_has_symlink; then task_build+=(--symlink-install); fi
if ! $task_has_build_type; then task_cmake_defaults+=(-DCMAKE_BUILD_TYPE=Release); fi
# dev.sh sets ATD_SERIAL_ACCESS for Jetson containers only. Use a CMake
# preload so unrelated packages don't warn about unused ATD options.
task_jetson=false
if [[ "${ATD_SERIAL_ACCESS:-0}" = 1 ]]; then task_jetson=true; fi
if $task_full; then
    task_cmake_defaults+=("-C${task_script_dir}/lib/full.cmake")
elif $task_jetson; then
    task_cmake_defaults+=("-C${task_script_dir}/lib/vehicle.cmake")
    if $task_ndt && ! $task_offline_explicit; then
        task_cmake_defaults+=(-DATD_BUILD_OFFLINE_TOOLS=ON)
    fi
fi
task_has_cmake=false
task_parallel_option=''
task_jobs=''
task_has_executor=false
while (($#)); do
    task_arg="$1"
    shift
    task_cmake_value="$task_arg"
    case "$task_arg" in --cmake-args=*) task_cmake_value="${task_arg#*=}" ;; esac
    case "$task_cmake_value" in
        -DPython3_EXECUTABLE=*|-DPython3_EXECUTABLE:*=*|-DPYTHON_EXECUTABLE=*|-DPYTHON_EXECUTABLE:*=*)
            fail 'Python interpreter は ros 環境に固定します。Python executable の CMake 上書きは指定しないでください' ;;
    esac
    case "$task_arg" in
        --full) ;;
        --jobs|--jobs=*|--package-workers|--package-workers=*)
            [[ -z "$task_parallel_option" ]] || fail '--jobs / --package-workers はどちらか一方を一度だけ指定してください'
            task_parallel_option="${task_arg%%=*}"
            if [[ "$task_arg" = "$task_parallel_option" ]]; then
                task_jobs="${1:-}"
            else
                task_jobs="${task_arg#*=}"
            fi
            [[ "$task_jobs" =~ ^[1-9][0-9]*$ ]] || fail "$task_parallel_option には正の整数を指定してください"
            if [[ "$task_arg" = "$task_parallel_option" ]]; then shift; fi
            ;;
        --executor|--executor=*|--parallel-workers|--parallel-workers=*)
            task_has_executor=true
            task_build+=("$task_arg")
            ;;
        --cmake-args|--cmake-args=*)
            $task_has_cmake && fail '--cmake-args は一度だけ指定してください'
            task_has_cmake=true
            task_build+=(--cmake-args "${task_cmake_defaults[@]}")
            if [[ "$task_arg" != --cmake-args && -n "$task_cmake_value" ]]; then task_build+=("$task_cmake_value"); fi
            ;;
        *) task_build+=("$task_arg") ;;
    esac
done
if $task_jetson && [[ -z "$task_parallel_option" ]] && ! $task_has_executor; then
    task_parallel_option=--jobs
    task_jobs=2
fi
if [[ -n "$task_parallel_option" ]]; then
    ! $task_has_executor || fail "$task_parallel_option と --executor / --parallel-workers は併用できません"
    if [[ "$task_parallel_option" = --package-workers ]]; then
        task_build+=(--executor parallel --parallel-workers "$task_jobs")
        task_package_workers="$task_jobs"
        task_cmake_jobs=1
    else
        task_build+=(--executor sequential)
        task_package_workers=1
        task_cmake_jobs="$task_jobs"
    fi
fi
if ! $task_has_cmake; then task_build+=(--cmake-args "${task_cmake_defaults[@]}"); fi
atd_python_describe
atd_python_sync
atd_python_activate
cd -- "$task_workspace"
if $task_full; then
    printf 'ATD Build: 全機能（オフライン処理・テストを含む。CMake の明示指定を優先）\n'
elif $task_jetson; then
    printf 'ATD Build: Jetson 車載用（標準では点群取得・bag 再生・Gazebo・テストを省略。全機能は --full）\n'
fi
if [[ -n "$task_parallel_option" ]]; then
    # MAKEFLAGS の -j で colcon-cmake の CPU 数に基づく引数追加を抑え、CMake 側にも上限を渡す。
    export MAKEFLAGS="-j${task_cmake_jobs}" CMAKE_BUILD_PARALLEL_LEVEL="$task_cmake_jobs"
    printf 'ATD Build: パッケージ同時実行 上限 %s / パッケージ内 CMake ジョブ 上限 %s\n' \
        "$task_package_workers" "$task_cmake_jobs"
fi
exec "${task_build[@]}"
