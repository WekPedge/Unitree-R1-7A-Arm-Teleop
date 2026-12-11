#!/bin/bash
# 启动网页控制台。
#
# 页面资源与关节标定都按本脚本所在目录解析，所以在任何目录下调用都能跑；
# "找不到 web/index.html" 与 "找不到 joint_calib_right.txt" 这两个老问题都在这里处理掉。
#
#   ./run_web.sh --sim          模拟臂，不碰硬件
#   ./run_web.sh                网页连接真机默认 /dev/ttyUSB1
#   ./run_web.sh --tty /dev/ttyUSB3 --port 8421
set -eu

here="$(cd "$(dirname "$0")" && pwd)"
bin="$here/bin/r1_7a_web"

if [ ! -x "$bin" ]; then
  echo "还没有编译：先跑 ./build.sh（或直接用包内自带的 bin/r1_7a_web）" >&2
  exit 1
fi

exec "$bin" \
  --web-dir "$here/web" \
  --calib "$here/config/joint_calib_right.txt" \
  "$@"
