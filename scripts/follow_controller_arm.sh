#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source "$root/drivers/install/setup.bash"
source "$root/Terminal_Control/install/local_setup.bash"
exec /usr/bin/python3 -B "$root/Controller_Arm/follow.py" "$@"
