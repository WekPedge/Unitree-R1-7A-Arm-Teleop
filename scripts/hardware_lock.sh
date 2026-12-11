#!/usr/bin/env bash

workspace_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
hardware_lock=${R1_HARDWARE_LOCK:-"$workspace_dir/.run/hardware.lock"}

# Keep FD 8 open in the long-lived child so the lock survives the start script.
acquire_hardware_lock() {
    local owner=$1 active=
    if [[ $hardware_lock != /* ]]; then
        printf '%s\n' 'R1_HARDWARE_LOCK must be an absolute path.' >&2
        return 1
    fi
    umask 077
    mkdir -p -- "$(dirname -- "$hardware_lock")" || return 1
    exec 8<>"$hardware_lock" || return 1
    if ! flock -n 8; then
        read -r active < "$hardware_lock" || true
        case $active in
            driver)
                printf '%s\n' '传统控制仍在运行。请先执行 ./scripts/motor_enable.sh stop。' >&2 ;;
            gravity_compensation|roboplan_record)
                printf '算法服务 %s 正在运行。请先执行 ./scripts/%s.sh stop。\n' "$active" "$active" >&2 ;;
            console)
                printf '%s\n' '网页控制台仍在运行。请先在其终端按 Ctrl+C 退出。' >&2 ;;
            *)
                printf '%s\n' '另一控制进程正在启动或运行。请先停止该进程。' >&2 ;;
        esac
        exec 8>&-
        return 1
    fi
    printf '%s\n' "$owner" > "$hardware_lock"
}

# Catch a ROS driver started directly or with the old launch scripts.
require_no_other_driver() {
    local executable path executable_link target
    executable="$workspace_dir/drivers/install/r1_arm_driver/lib/r1_arm_driver/arm_driver"
    path=$(realpath -m -- "$executable") || return 1
    for executable_link in /proc/[0-9]*/exe; do
        target=$(readlink -- "$executable_link" 2>/dev/null) || continue
        if [[ $target == "$path" || $target == "$path (deleted)" ]]; then
            printf '%s\n' '传统控制仍在运行。请先执行 ./scripts/motor_enable.sh stop，或从原启动终端停止驱动。' >&2
            return 1
        fi
    done
    return 0
}

require_free_tty() {
    local port=$1 detail code=0
    if [[ $port != /dev/* || ! -c $port || ! -r $port || ! -w $port ]]; then
        printf '串口不存在或没有读写权限：%s\n' "$port" >&2
        return 1
    fi
    # psmisc fuser interprets "--" as a signal option on this host.
    detail=$(fuser -s "$port" 2>&1) || code=$?
    if ((code == 0)); then
        printf '串口已被其他进程打开：%s\n' "$port" >&2
        return 1
    elif ((code != 1)) || [[ -n $detail ]]; then
        printf '无法检查串口占用情况：%s %s\n' "$port" "$detail" >&2
        return 1
    fi
}
