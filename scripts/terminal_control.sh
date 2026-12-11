#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
if [[ ${1:-} == start && ${2:-} != --help && ${2:-} != -h ]]; then
    if [[ ! -r "$root/drivers/install/setup.bash" || ! -r "$root/Terminal_Control/install/setup.bash" ]]; then
        printf '%s\n' '请先构建 drivers/ 和 Terminal_Control/。' >&2
        exit 1
    fi
    source "$root/drivers/install/setup.bash"
    source "$root/Terminal_Control/install/local_setup.bash"
fi
exec /usr/bin/python3 "$root/Terminal_Control/session.py" "$@"
