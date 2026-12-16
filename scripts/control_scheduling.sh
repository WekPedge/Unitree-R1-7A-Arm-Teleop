#!/usr/bin/env bash

# Run in the actual control process. Linux preserves timer slack across exec
# and newly created threads. Keep a tighter caller setting and tolerate /proc
# restrictions. The SDK still requests its full 200 us inter-packet delay.
r1_control_exec() {
    local slack=/proc/self/timerslack_ns current
    if [[ -r $slack && -w $slack ]] && read -r current <"$slack" &&
        [[ $current =~ ^[0-9]+$ ]] && (( current > 10000 )); then
        if ! printf '%s\n' 10000 >"$slack"; then
            printf '%s\n' '无法调整定时器唤醒余量，沿用系统设置。' >&2
        fi
    fi
    exec "$@"
}
