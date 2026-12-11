#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
project="$root/Terminal_Control"
deps="$project/.deps"
pinocchio_source="$root/algo/algo/pinocchio"
sdk_model="$root/SDK/r1-7a_sdk/urdf/R1-7a-DEX1-R.zip"

if [[ ${1:-} == -h || ${1:-} == --help ]]; then
    printf '用法: %s [--prepare-only]\n' "$0"
    exit 0
fi
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --prepare-only ) ]]; then
    printf '用法: %s [--prepare-only]\n' "$0" >&2
    exit 2
fi
if [[ $(uname -m) != x86_64 || ! -d "$pinocchio_source/lib/x86_64" ]]; then
    printf '%s\n' '需要工作空间的 x86_64 Pinocchio 4.1 资产。' >&2
    exit 1
fi

mkdir -p "$deps/model" "$deps/pinocchio/include" "$deps/pinocchio/lib" "$deps/packages"
touch "$deps/COLCON_IGNORE"
exec 9>"$deps/build.lock"
flock -x 9

cp -a "$pinocchio_source/include/." "$deps/pinocchio/include/"
for library in default parsers; do
    cp -a "$pinocchio_source/lib/x86_64/libpinocchio_${library}.so"* "$deps/pinocchio/lib/"
done

install_compat_library() {
    local url=$1 sha=$2 soname=$3 package staging
    package="$deps/packages/${url##*/}"
    if ! printf '%s  %s\n' "$sha" "$package" | sha256sum --check --status 2>/dev/null; then
        staging="$package.part"
        if [[ -f $root/algo/.cache/algo-deps/packages/${url##*/} ]] &&
            printf '%s  %s\n' "$sha" "$root/algo/.cache/algo-deps/packages/${url##*/}" |
                sha256sum --check --status; then
            cp -- "$root/algo/.cache/algo-deps/packages/${url##*/}" "$staging"
        else
            curl --fail --silent --show-error --location --retry 2 --max-time 90 --output "$staging" "$url"
        fi
        printf '%s  %s\n' "$sha" "$staging" | sha256sum --check --status
        mv -- "$staging" "$package"
    fi
    dpkg-deb -x "$package" "$deps/packages/extracted"
    install -m 644 "$deps/packages/extracted/usr/lib/x86_64-linux-gnu/$soname" "$deps/pinocchio/lib/$soname"
}

archive=https://archive.ubuntu.com/ubuntu/pool/universe
install_compat_library \
    "$archive/b/boost1.74/libboost-filesystem1.74.0_1.74.0+ds1-23.1ubuntu3_amd64.deb" \
    b8992ee38a6d0f24dbee9417e580c740e10057c884a5ea245adcf697cc246c08 libboost_filesystem.so.1.74.0
install_compat_library "$archive/u/urdfdom/liburdfdom-model3.0_3.0.1-1_amd64.deb" \
    d3d3cab6ff71673abc12c89e63ad4f1f086ab35de6383b53a33f321b00dac44d liburdfdom_model.so.3.0

# Extract only the versioned robot description and native mesh files.
/usr/bin/python3 - "$sdk_model" "$deps/model" <<'PY'
import sys
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

model = "R1-7a-DEX1-R-2"
urdf = f"{model}/urdf/{model}.urdf"
meshes = [f"{model}/meshes/{name}.STL" for name in (
    "base_link", *(f"Link{i}" for i in range(1, 8)), "Link_finger_1", "Link_finger_2")]
destination = Path(sys.argv[2])
with ZipFile(sys.argv[1]) as source:
    members = {tuple(PurePosixPath(name).parts[-3:]): name
               for name in source.namelist() if not name.endswith("/")}
    for path in [urdf, *meshes]:
        target = destination / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(source.read(members[tuple(PurePosixPath(path).parts)]))
PY

if [[ ${1:-} == --prepare-only ]]; then exit 0; fi

if [[ ! -f "$root/drivers/install/setup.bash" ]]; then
    printf '%s\n' '请先在 drivers/ 中构建 ROS 2 驱动消息包。' >&2
    exit 1
fi
source "$root/drivers/install/setup.bash"
cd "$project"
CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}" \
    colcon build --base-paths "$project" --packages-select r1_terminal_control \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        "-DPINOCCHIO_ROOT=$deps/pinocchio" "-DPINOCCHIO_COMPAT_DIR=$deps/pinocchio/lib"
/usr/bin/python3 "$project/prepare_mujoco.py" \
    --urdf "$deps/model/R1-7a-DEX1-R-2/urdf/R1-7a-DEX1-R-2.urdf" \
    --output "$deps/model/r1_7a_view.xml"
