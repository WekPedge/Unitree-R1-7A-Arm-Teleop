#!/usr/bin/env bash
set -euo pipefail

source "$(dirname -- "${BASH_SOURCE[0]}")/hardware_lock.sh"
console_script="$workspace_dir/console/r1_7a_web_console-1.0.0/run_web.sh"

if [[ ${1:-} == -h || ${1:-} == --help ]]; then
    exec "$console_script" "$@"
fi

# A browser session can change from simulation to real hardware at any time.
acquire_hardware_lock console
require_no_other_driver
args=("$@")
for ((index=0; index+1<${#args[@]}; ++index)); do
    if [[ ${args[index]} == --tty ]]; then
        require_free_tty "${args[index+1]}"
    fi
done

# The vendor process can launch a browser. Only the supervisor retains the
# lock, so an open browser cannot keep the lock after the console exits.
console_pid=
forward_signal() {
    if [[ -n $console_pid ]]; then kill -s "$1" "$console_pid" 2>/dev/null || true; fi
}
trap 'forward_signal INT' INT
trap 'forward_signal TERM' TERM
trap 'forward_signal TERM' HUP
env --default-signal=INT -- "$console_script" "$@" 8>&- &
console_pid=$!
while :; do
    status=0
    wait "$console_pid" || status=$?
    if ! kill -0 "$console_pid" 2>/dev/null; then break; fi
done
exit "$status"
