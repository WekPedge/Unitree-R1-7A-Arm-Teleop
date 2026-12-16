#!/usr/bin/env bash
# Keep ROS Python packages and the CPU conversion environment separate.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
if [[ ! -x "$here/.venv/bin/python" ]]; then
    echo "请先运行 $here/setup_export.sh 准备隔离的离线导出环境。" >&2
    exit 1
fi
export XDG_CACHE_HOME="$here/.cache" TMPDIR="$here/.cache/tmp"
export HF_HOME="$here/.cache/huggingface" HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1
export HF_HUB_DISABLE_TELEMETRY=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$TMPDIR" "$HF_HOME"
exec "$here/.venv/bin/python" -I -B "$here/lerobot_export.py" "$@"
