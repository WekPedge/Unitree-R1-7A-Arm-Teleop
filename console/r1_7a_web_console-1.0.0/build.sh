#!/bin/bash
# 编译网页控制台。产物固定写到 <包根>/bin/r1_7a_web。
#
#   ./build.sh              # 按本机架构自动选 x86 / arm64
#   ./build.sh x86          # 强制 x86
#   ./build.sh arm64        # 强制 aarch64
#   R1_7A_SDK_DIR=/path ./build.sh   # 指定另一个兼容的七轴 SDK
#
# 只依赖系统 g++：预编译的 libmotor_controller.so 是 libstdc++ ABI，用 clang+libc++
# 或 zig 之类会链接失败。
set -eu

here="$(cd "$(dirname "$0")" && pwd)"

usage() {
  echo "usage: $0 [x86|arm64]"
  echo
  echo "  x86    link thirdparty/motor_controller/lib/x86 (default on x86_64)"
  echo "  arm64  link thirdparty/motor_controller/lib/aarch64 (default on aarch64)"
  echo
  echo "env: R1_7A_SDK_DIR  七轴 SDK 根目录（本仓库默认使用 algo/）"
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  x86|x86_64|amd64)   platform=x86 ;;
  arm64|aarch64)      platform=aarch64 ;;
  "")                 platform="" ;;
  *)                  echo "未知平台: $1" >&2; usage; exit 1 ;;
esac

if [ -z "$platform" ]; then
  case "$(uname -m)" in
    x86_64|amd64)   platform=x86 ;;
    aarch64|arm64)  platform=aarch64 ;;
    *)              echo "无法识别的架构: $(uname -m)，请显式传 x86 或 arm64" >&2; exit 1 ;;
  esac
fi

echo "平台: $platform"

args=(-S "$here" -B "$here/build" -DR1_7A_PLATFORM="$platform")
if [ "${R1_7A_SDK_DIR:-}" != "" ]; then
  args+=(-DR1_7A_SDK_DIR="$R1_7A_SDK_DIR")
fi

cmake "${args[@]}"
cmake --build "$here/build" -j"$(nproc 2>/dev/null || echo 4)"

echo
echo "完成: $here/bin/r1_7a_web"
echo "启动: $here/run_web.sh --sim"
