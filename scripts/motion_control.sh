#!/usr/bin/env bash
set -euo pipefail

source "$(dirname -- "${BASH_SOURCE[0]}")/driver_shell_common.sh"

usage() {
    printf '%s\n' 'Usage: motion_control.sh start|status|stop|fault_reset'
}

start_motion() {
    local bag_path recorder_name pid result
    if process_from_file "$recorder_pid_file" >/dev/null; then
        driver_error 'A recording is already active. Use status or stop.'
        return 1
    fi
    transition status >/dev/null || return $?
    if [[ -e $recorder_path_file ]]; then
        driver_error 'A previous recording remains in the session. Run motion_control.sh stop first.'
        return 1
    fi
    mkdir -p -- "$bag_dir"
    bag_path="$bag_dir/r1_arm_$(date +%Y%m%d_%H%M%S_%N)"
    recorder_name="r1_arm_bag_$$_$RANDOM"
    printf '%s\n' "$bag_path" > "$recorder_path_file"
    local -a topics=(/r1_arm/command /r1_arm/applied_command /r1_arm/feedback)
    local -a recorder_priority=()
    if [[ ${R1_RECORD_CARTESIAN:-0} == 1 ]]; then
        topics+=(/r1_arm/cartesian/{reference,target,correction,pose,status})
    fi
    if [[ ${R1_RECORD_LEADER:-0} == 1 ]]; then
        topics+=(/r1_arm/leader/target /r1_arm/cartesian/status)
        # nice execs the recorder in place, preserving its PID and SIGINT handling.
        recorder_priority=(nice -n 5)
    fi
    env --default-signal=INT --default-signal=QUIT setsid "${recorder_priority[@]}" ros2 bag record \
        --node-name "$recorder_name" --disable-keyboard-controls --include-unpublished-topics \
        --output "$bag_path" --topics "${topics[@]}" \
        </dev/null >"$run_dir/recorder.log" 2>&1 9>&- &
    pid=$!
    if ! remember_process "$pid" "$recorder_pid_file" ||
        ! python3 "$transition_client" wait-recorder "$recorder_name" ||
        ! process_from_file "$recorder_pid_file" >/dev/null; then
        driver_error "Recording could not start. See $run_dir/recorder.log."
        stop_recorder || true
        return 1
    fi

    if transition start; then
        printf 'rosbag: %s\n' "$bag_path"
    else
        result=$?
        if [[ $result == 1 ]]; then
            stop_recorder || true
        else
            driver_error 'Motion start was not confirmed. Recording is still running. Use status or stop.'
        fi
        return "$result"
    fi
}

motion_status() {
    transition status || return $?
    if [[ -e $recorder_path_file ]] && ! process_from_file "$recorder_pid_file" >/dev/null; then
        driver_error "The session recorder is no longer running. See $run_dir/recorder.log."
        return 1
    fi
}

if [[ $# == 1 && ( $1 == -h || $1 == --help ) ]]; then usage; exit 0; fi
if [[ $# != 1 || ! $1 =~ ^(start|status|stop|fault_reset)$ ]]; then usage >&2; exit 1; fi
driver_init
require_driver
case $1 in
    start) start_motion ;;
    status) motion_status ;;
    stop) transition stop && stop_recorder ;;
    fault_reset) transition fault_reset ;;
esac
