#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source "$root/drivers/install/setup.bash"
exec /usr/bin/python3 -B "$root/Controller_Arm/diagnose_follow_timing.py" "$@"
