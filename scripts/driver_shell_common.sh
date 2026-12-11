#!/usr/bin/env bash

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
source "$script_dir/hardware_lock.sh"
driver_dir="$workspace_dir/drivers"
transition_client="$script_dir/driver_shell_client.py"

driver_error() {
    printf '%s\n' "$*" >&2
}

driver_subdir() {
    local value=$1 path
    if [[ $value != /* ]]; then value="$driver_dir/$value"; fi
    path=$(realpath -m -- "$value") || return 1
    if [[ $path != "$driver_dir/"* ]]; then
        driver_error "Path must be inside drivers/: $value"
        return 1
    fi
    printf '%s\n' "$path"
}

driver_init() {
    run_dir=$(driver_subdir "${R1_RUN_DIR:-.run}") || return 1
    if [[ -n ${R1_BAG_DIR:-} ]]; then
        bag_dir=$(driver_subdir "$R1_BAG_DIR") || return 1
    else
        bag_dir="$workspace_dir/rosbags"
    fi
    driver_pid_file="$run_dir/driver.pid"
    recorder_pid_file="$run_dir/recorder.pid"
    recorder_path_file="$run_dir/recorder.path"
    domain_id=${ROS_DOMAIN_ID:-0}

    if [[ ! -r "$driver_dir/install/setup.bash" ]]; then
        driver_error "Build the ROS workspace in drivers/ before running the scripts."
        return 1
    fi

    umask 077
    mkdir -p -- "$run_dir" || return 1
    exec 9>"$run_dir/lock"
    flock -x 9 || return 1
    if [[ -s "$run_dir/domain" ]] && process_from_file "$driver_pid_file" >/dev/null; then
        if [[ $(<"$run_dir/domain") != "$domain_id" ]]; then
            driver_error "The running driver uses ROS_DOMAIN_ID=$(<"$run_dir/domain")."
            return 1
        fi
    fi

    export ROS_DOMAIN_ID="$domain_id"
    export ROS_LOG_DIR="$run_dir/ros_logs"
    set +u
    source "$driver_dir/install/setup.bash"
    set -u
}

# Linux process start ticks distinguish a live child from a reused PID.
process_start_ticks() {
    local stat
    local -a fields
    { stat=$(<"/proc/$1/stat"); } 2>/dev/null || return 1
    read -r -a fields <<< "${stat##*) }"
    [[ ${fields[0]:-Z} != Z && ${fields[0]:-X} != X && -n ${fields[19]:-} ]] || return 1
    printf '%s\n' "${fields[19]}"
}

remember_process() {
    local pid=$1 path=$2 start_ticks
    start_ticks=$(process_start_ticks "$pid") || return 1
    printf '%s %s\n' "$pid" "$start_ticks" > "$path"
}

process_from_file() {
    local path=$1 pid start_ticks actual_ticks
    [[ -r $path ]] || return 1
    read -r pid start_ticks < "$path" || return 1
    [[ $pid =~ ^[1-9][0-9]*$ && $start_ticks =~ ^[0-9]+$ ]] || return 1
    actual_ticks=$(process_start_ticks "$pid") || return 1
    [[ $actual_ticks == "$start_ticks" ]] || return 1
    printf '%s\n' "$pid"
}

wait_process_exit() {
    local path=$1 attempt
    for ((attempt=0; attempt<100; ++attempt)); do
        if ! process_from_file "$path" >/dev/null; then return 0; fi
        sleep 0.1
    done
    return 1
}

require_driver() {
    if ! process_from_file "$driver_pid_file" >/dev/null; then
        driver_error 'Driver process is unavailable. Run motor_enable.sh start first.'
        return 1
    fi
}

transition() {
    python3 "$transition_client" transition "$1"
}

stop_recorder() {
    local pid path
    if pid=$(process_from_file "$recorder_pid_file"); then
        kill -INT "$pid" || return 1
        if ! wait_process_exit "$recorder_pid_file"; then
            driver_error "Recorder is still finalizing. See $run_dir/recorder.log."
            return 1
        fi
    fi
    if [[ -s $recorder_path_file ]]; then
        path=$(<"$recorder_path_file")
        if [[ -s "$path/metadata.yaml" ]]; then
            printf 'rosbag: %s\n' "$path"
        else
            driver_error "Recorder did not finalize metadata for $path. See $run_dir/recorder.log."
            rm -f -- "$recorder_pid_file" "$recorder_path_file"
            return 1
        fi
    fi
    rm -f -- "$recorder_pid_file" "$recorder_path_file"
}
