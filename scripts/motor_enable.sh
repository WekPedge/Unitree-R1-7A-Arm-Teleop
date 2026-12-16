#!/usr/bin/env bash
set -euo pipefail

source "$(dirname -- "${BASH_SOURCE[0]}")/driver_shell_common.sh"
source "$script_dir/control_scheduling.sh"

usage() {
    printf '%s\n' 'Usage: motor_enable.sh start [--sim | --tty DEVICE] [--ros-args ...]' \
        '       motor_enable.sh stop|status' \
        'Default backend: simulation. Use --tty with the real serial device to enable hardware.'
}

start_driver() {
    local sim=true port= prefix binary pid
    case ${1:-} in
        --sim) shift ;;
        --tty)
            if [[ $# -lt 2 || $2 != /dev/* ]]; then usage >&2; return 1; fi
            sim=false
            port=$2
            shift 2
            ;;
    esac
    local -a parameters=()
    if (($#)); then
        if [[ $1 != --ros-args ]]; then usage >&2; return 1; fi
        shift
        parameters=("$@")
    fi
    parameters+=(-p "sim:=$sim")
    if [[ -n $port ]]; then parameters+=(-p "port:=$port"); fi

    if process_from_file "$driver_pid_file" >/dev/null; then
        driver_error 'Driver already running. Use status or stop.'
        return 1
    fi
    if process_from_file "$recorder_pid_file" >/dev/null; then
        driver_error 'A previous recorder is still running. Run motor_enable.sh stop first.'
        return 1
    fi
    prefix=$(ros2 pkg prefix r1_arm_driver)
    binary="$prefix/lib/r1_arm_driver/arm_driver"
    if [[ ! -x $binary ]]; then
        driver_error "Driver executable is missing: $binary"
        return 1
    fi

    acquire_hardware_lock driver || return 1
    if [[ $sim == false || -z ${R1_HARDWARE_LOCK:-} ]]; then
        require_no_other_driver || return 1
    fi
    if [[ -n $port ]]; then require_free_tty "$port" || return 1; fi

    printf '%s\n' "$domain_id" > "$run_dir/domain"
    r1_control_exec env --default-signal=INT --default-signal=QUIT setsid "$binary" \
        --ros-args "${parameters[@]}" </dev/null >"$run_dir/driver.log" 2>&1 9>&- &
    pid=$!
    if ! remember_process "$pid" "$driver_pid_file"; then
        driver_error "Driver exited during launch. See $run_dir/driver.log."
        return 1
    fi
    if ! transition enable; then
        driver_error "Enable was not confirmed. Check status and $run_dir/driver.log, then use stop before retrying."
        return 1
    fi
}

stop_driver() {
    local pid result=0
    if ! pid=$(process_from_file "$driver_pid_file"); then
        stop_recorder
        printf '%s\n' 'Driver is already stopped.'
        return
    fi
    transition disable || return $?
    if ! stop_recorder; then result=1; fi
    if process_from_file "$driver_pid_file" >/dev/null; then
        kill -TERM "$pid" || return 1
        if ! wait_process_exit "$driver_pid_file"; then
            driver_error "Driver was disabled and is still shutting down. See $run_dir/driver.log."
            return 1
        fi
    fi
    rm -f -- "$driver_pid_file" "$run_dir/domain"
    return "$result"
}

case ${1:-} in
    start) shift; driver_init; start_driver "$@" ;;
    stop) [[ $# == 1 ]] || { usage >&2; exit 1; }; driver_init; stop_driver ;;
    status) [[ $# == 1 ]] || { usage >&2; exit 1; }; driver_init; require_driver; transition status ;;
    -h|--help) usage ;;
    *) usage >&2; exit 1 ;;
esac
