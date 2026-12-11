#!/usr/bin/env bash
set -euo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
algo_dir="$workspace/algo"
cache="$algo_dir/.cache/algo-deps"
packages="$cache/packages"
runtime="$cache/root"
compat="$runtime/usr/lib/x86_64-linux-gnu"
archive_repo=https://archive.ubuntu.com/ubuntu/pool/universe

usage() {
    printf '用法: %s\n' "$0"
    printf '%s\n' '构建本机 x86_64 算法示例。兼容库和解压后的模型均保存在 algo/ 内。'
}

if [[ $# == 1 && ( $1 == -h || $1 == --help ) ]]; then
    usage
    exit 0
fi
if [[ $# != 0 ]]; then
    usage >&2
    exit 2
fi

for tool in cmake c++ curl dpkg-deb flock ldd make sha256sum tar; do
    if ! command -v "$tool" >/dev/null; then
        printf '缺少构建工具: %s\n' "$tool" >&2
        exit 1
    fi
done
if [[ $(uname -m) != x86_64 ]]; then
    printf '%s\n' '此封装使用 x86_64 兼容库，请在 x86_64 主机运行。' >&2
    exit 1
fi
if [[ ! -x $algo_dir/build.sh || ! -f $algo_dir/urdf/URDF_R1-7A.tar.gz ]]; then
    printf '%s\n' '缺少算法 SDK 构建脚本或 URDF 压缩包，请检查 algo/。' >&2
    exit 1
fi

mkdir -p -- "$packages" "$runtime"
exec 9>"$cache/build.lock"
flock -x 9

verify_checksum() {
    printf '%s  %s\n' "$1" "$2" | sha256sum --check --status
}

prepare_package() {
    local url=$1 checksum=$2 path temporary
    path="$packages/${url##*/}"
    if ! verify_checksum "$checksum" "$path" 2>/dev/null; then
        temporary=$(mktemp -- "$packages/.download.XXXXXX")
        if ! curl --fail --silent --show-error --location --retry 2 --max-time 90 \
            --output "$temporary" "$url" || ! verify_checksum "$checksum" "$temporary"; then
            rm -f -- "$temporary"
            printf '下载失败或校验未通过: %s\n' "$url" >&2
            return 1
        fi
        mv -- "$temporary" "$path"
    fi
    dpkg-deb -x "$path" "$runtime"
}

# Ubuntu Noble Boost and Ubuntu Jammy urdfdom provide the SONAMEs required
# by the SDK's prebuilt Pinocchio 4.1 parser. Keep both private to this build.
prepare_package \
    "$archive_repo/b/boost1.74/libboost-filesystem1.74.0_1.74.0+ds1-23.1ubuntu3_amd64.deb" \
    b8992ee38a6d0f24dbee9417e580c740e10057c884a5ea245adcf697cc246c08
prepare_package \
    "$archive_repo/u/urdfdom/liburdfdom-model3.0_3.0.1-1_amd64.deb" \
    d3d3cab6ff71673abc12c89e63ad4f1f086ab35de6383b53a33f321b00dac44d

tar -xzf "$algo_dir/urdf/URDF_R1-7A.tar.gz" --skip-old-files -C "$algo_dir/urdf"

# The parser has its own RUNPATH. Linking its two ABI dependencies directly
# makes the executable resolve them through its private RPATH on launch.
boost="$compat/libboost_filesystem.so.1.74.0"
urdfdom="$compat/liburdfdom_model.so.3.0"
export LDFLAGS="${LDFLAGS:+$LDFLAGS }-Wl,--push-state,--no-as-needed \"$boost\" \"$urdfdom\" -Wl,--pop-state,-rpath,\"$compat\",-rpath-link,\"$compat\""
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"

if ! "$algo_dir/build.sh" x86 --with-algo; then
    printf '%s\n' '编译失败。请检查 SDK 构建输出，以及 eigen3、Boost、urdfdom 和 console-bridge 开发头文件。' >&2
    exit 1
fi
for binary in gravity_compensation roboplan_record; do
    if ! dependencies=$(env -u LD_LIBRARY_PATH -u LD_PRELOAD LC_ALL=C ldd -r "$algo_dir/bin/$binary" 2>&1) ||
        [[ $dependencies == *'not found'* || $dependencies == *'undefined symbol'* ]]; then
        printf '%s 的动态库检查失败:\n%s\n' "$binary" "$dependencies" >&2
        exit 1
    fi
    printf '已通过动态库检查: %s\n' "$algo_dir/bin/$binary"
done
