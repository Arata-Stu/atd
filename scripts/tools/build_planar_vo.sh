#!/usr/bin/env bash
# Notebook / Jetson で各 GPU 用にビルド。apt 版や colcon の install 空間には書き込まない。
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
# 通常はイメージ作成中に実行する。引数なしは開発者向けのローカル再ビルド。
case "${1:-}" in
    --image)
        image=true
        cache=/var/cache/atd-cuvslam
        case "$(dpkg --print-architecture)" in
            amd64) arch=89; jobs=8; offline=ON ;;  # Notebook RTX 4060
            arm64) arch=87; jobs=2; offline=OFF ;; # Jetson Orin Nano
            *) echo '対応していない CUDA ターゲットです' >&2; exit 1 ;;
        esac ;;
    '')
        image=false
        cache="$root/.cache/planar_vo"
        source "$root/scripts/lib/detect_host.sh"
        atd_in_container || { echo '開発用の再ビルドは atd dev 内で実行してください。' >&2; exit 1; }
        case "$(uname -m)/$(detect_atd_host)" in
            x86_64/pc) jobs=8; offline=ON ;;
            aarch64/jetson) jobs=2; offline=OFF ;;
            *) echo 'Notebook または Jetson の開発コンテナが必要です。' >&2; exit 1 ;;
        esac ;;
    *) echo '使い方: build_planar_vo.sh [--image]' >&2; exit 2 ;;
esac
source /opt/ros/lyrical/setup.bash
set -u
revision=a3896cc6b0dd4daf713320c81e58944254d87358
sha=35077bf2ce89cc0de39c4bc8f0ad2e811c9a7fabad719f2ffd63909167da2f4f
vo="$root/ros2_ws/src/atd_localization/planar_vo"
mkdir -p "$cache"
cd "$cache"
exec 9>build.lock
flock -n 9 || { echo '別の planar_vo ビルドが実行中です。' >&2; exit 1; }
if ! $image; then
# ローカル再ビルドに限って GPU 0 の SM を検出する。
arch="$(/usr/bin/python3 - <<'PYTHON'
import ctypes as c
cuda = c.CDLL('libcuda.so.1')
device, major, minor = c.c_int(), c.c_int(), c.c_int()
if (cuda.cuInit(0) or cuda.cuDeviceGet(c.byref(device), 0)
        or cuda.cuDeviceComputeCapability(c.byref(major), c.byref(minor), device)):
    raise SystemExit('CUDA デバイス 0 の compute capability を取得できません')
print(f'{major.value}{minor.value}')
PYTHON
)"
fi
[[ "$arch" =~ ^[1-9][0-9]+$ ]] || { echo 'CUDA compute capability が不正です。' >&2; exit 1; }
if [[ ! -f cuvslam.tar.gz ]]; then
    curl -fLSs --retry 3 "https://codeload.github.com/nvidia-isaac/cuVSLAM/tar.gz/$revision" -o cuvslam.tar.gz.part
    echo "$sha  cuvslam.tar.gz.part" | sha256sum -c -
    mv cuvslam.tar.gz.part cuvslam.tar.gz
fi
echo "$sha  cuvslam.tar.gz" | sha256sum -c -
patches=("$vo"/{vo,sba,fixed_map}.patch)
id="$({ printf '%s\n' "$revision" atd-cmake-v1; cat "${patches[@]}"; } | sha256sum | cut -c1-16)"
src="$cache/src-$id"
if [[ ! -d "$src" ]]; then
    staging="$(mktemp -d "$cache/extract.XXXXXXXX")"
    tar -xzf cuvslam.tar.gz --strip-components=1 -C "$staging"
    for change in "${patches[@]}"; do
        patch -d "$staging" -p1 --batch --fuzz=0 < "$change"
    done
    # アーカイブの親にある ATD の git hash を NVIDIA の版として表示しない。
    sed -i "/^# Get git hash/,/^# Set dirty flag/c\set(GIT_HASH $revision)\nset(GIT_HASH_SHORT ${revision:0:7})\nset(GIT_IS_DIRTY 1)" "$staging/cmake/UpdateVersion.cmake"
    printf '\nadd_subdirectory("${ATD_PLANAR_VO}" atd_planar_vo)\n' >> "$staging/CMakeLists.txt"
    mv "$staging" "$src"
fi
extra=()
if [[ -e build/CMakeCache.txt ]] && ! grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$src" build/CMakeCache.txt; then
    extra+=(--fresh)
fi
cmake "${extra[@]}" -S "$src" -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CUDA_ARCHITECTURES="$arch" -DUSE_CUDA=ON -DUSE_CUNLS=OFF -DUSE_TENSORRT=OFF \
    -DCUVSLAM_BUILD_ANYLOC_ENGINE=OFF -DCUVSLAM_BUILD_SHARED_LIB=OFF \
    -DFETCHCONTENT_UPDATES_DISCONNECTED=ON -DATD_PLANAR_VO="$vo" -DATD_BUILD_OFFLINE_TOOLS="$offline"
targets=(atd_gyro_z fixed_map_test ground_constraint_test gyro_prior_test gyro_stream_test planar_alignment_test)
tests='fixed_map|ground_constraint|gyro_prior|gyro_stream|planar_alignment'
outputs=(build/gyro_z/lib/libatd_gyro_z.so)
if [[ "$offline" == ON ]]; then
    targets+=(planar_vo_bag map_extractor)
    if ! $image; then
        targets+=(planar_pnp_test sba_test)
        tests+='|sba|planar_pnp'
    fi
    outputs+=(build/planar_vo_bag build/bin/map_extractor)
fi
cmake --build build --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-$jobs}" --target "${targets[@]}"
ctest --test-dir build -R "^($tests)_test$" --output-on-failure --no-tests=error
printf 'cuVSLAM %s + ATD %s · %s · SM %s\n' "$revision" "$id" "$(uname -m)" "$arch"
sha256sum "${outputs[@]}"

printf 'cuVSLAM=%s\npatches=%s\nsm=%s\ntracking_options=1\n' "$revision" "$id" "$arch" > build/build-info
if $image; then
    prefix=/opt/atd/planar_vo
    # /workspaces/atd は起動時に checkout で隠れる。実行に必要なファイルだけを残す。
    for item in "${outputs[@]}" build/gyro_z/share/ament_index/resource_index/rclcpp_components/atd_gyro_z; do
        install -D -m 0755 "$item" "$prefix/${item#build/}"
    done
    install -m 0644 "$vo/LICENSE.cuVSLAM" build/THIRD_PARTY_NOTICES.txt "$prefix/"
    install -m 0644 build/build-info "$prefix/"
    (cd "$prefix"; sha256sum "${outputs[@]#build/}" > SHA256SUMS)
fi
