#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
build="$root/Controller_Arm/build"
if [[ -f "$build/CMakeCache.txt" ]]; then
    cmake --build "$build" --target controller_arm_monitor --parallel 2 >/dev/null
else
    "$root/scripts/build_controller_arm.sh" >&2
fi
python="$root/Terminal_Control/.venv/bin/python"
if [[ ! -x "$python" ]]; then python=python3; fi
exec "$python" -B "$root/Controller_Arm/viewer.py" "$@"
