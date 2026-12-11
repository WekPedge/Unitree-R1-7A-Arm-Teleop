#!/usr/bin/env python3
"""Interactive leader calibration. The read-only C++ driver samples while we wait for Enter."""

import argparse
from collections import deque
from contextlib import contextmanager
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import tempfile
import time

from leader_stream import reader
from leader_mapping import (JOINTS, MAX_GAP_NS, PERIOD, REFERENCE, STILL_NS, Retry,
                            angle_at_unwrapped, check_saved, fit_sweep, stable_endpoint)
from preview import DEFAULT_SETTINGS, FollowMap, load_profile, reversals, table_follow_settings

HERE = Path(__file__).resolve().parent
DEFAULT_IDS = (1, 2, 3, 4, 5, 6, 7)
SESSION_FORMAT = "%Y%m%dT%H%M%S_%fZ"


def say(text):
    print(text, flush=True)


class Back(Exception):
    pass


def prompt(joint, servo, upper):
    side, hint, turn, q = (("上限", joint.upper_hint, "逆时针（正向）", joint.hi)
                           if upper else ("下限", joint.lower_hint, "顺时针（负向）", joint.lo))
    say(f"\n{joint.name} {side}  |  ID{servo}  |  局部正轴 {joint.axis}  |  目标 {math.degrees(q):+.2f}°")
    say(f"从关节局部 {joint.axis} 一侧看向轴心，{turn}慢慢转到止挡。"
        f"原标定视角下向{hint}。停稳后按 Enter。")


def capture(joint, ids, source):
    index = JOINTS.index(joint)
    servo = ids[index]
    window = deque()
    samples = []
    lower = None
    last_valid = None
    pending = False
    invalid = 0
    show_at = 0
    prompt(joint, servo, False)
    for ts, raw in source:
        # The producer uses CLOCK_MONOTONIC too. Never bind a key to a queued, old frame.
        if time.monotonic_ns() - ts > MAX_GAP_NS:
            if lower is not None:
                raise Retry("采集积压，请重新记录本关节")
            window.clear()
            continue
        value = raw[index]
        if value is None:
            window.clear()
            invalid += 1
            if invalid == 1:
                say(f"{joint.name} 的 ID{servo} 暂无有效回包，等待该轴恢复…")
            if invalid >= 50:
                raise RuntimeError(f"ID{servo} 连续 50 帧无效，请检查对应关系、接线和舵机状态")
            continue
        if not 0 <= value < PERIOD:
            raise RuntimeError(f"ID{servo} 收到非单圈读数 {value}，请核对舵机模式")
        if last_valid is not None and not 0 < ts - last_valid <= MAX_GAP_NS:
            window.clear()
            if lower is not None:
                raise Retry("采样间隔过长，无法确认过零方向")
        last_valid = ts
        invalid = 0
        window.append((ts, raw))
        while len(window) > 8 and ts - window[1][0] >= STILL_NS:
            window.popleft()
        if lower is not None:
            samples.append((ts, raw))

        if sys.stdout.isatty() and ts >= show_at:
            print(f"\r\033[K{joint.name}  ID{servo}  当前计数 {value:4d}", end="", flush=True)
            show_at = ts + 100_000_000
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line or line.strip().lower() == "q":
                raise KeyboardInterrupt
            key = line.strip().lower()
            if key == "r":
                raise Retry("已取消本次行程")
            if key == "b":
                raise Back
            if key:
                say("按 Enter 记录，r 重做当前轴，b 返回上一轴，q 退出。")
                continue
            pending = True
            if stable_endpoint(window, index) is None:
                say(f"已收到 Enter，请将 {joint.name} 保持在止挡处，该轴停稳后自动记录。")
        if not pending:
            continue
        endpoint = stable_endpoint(window, index)
        if endpoint is None:
            continue
        pending = False
        if lower is None:
            lower = endpoint
            samples = list(window)
            say(f"下限已记录，ID{servo} 计数 {lower}，正在连续采集整个行程。")
            prompt(joint, servo, True)
        else:
            params, unwrapped = fit_sweep(joint, ids, samples, lower, endpoint)
            return params, samples, unwrapped


@contextmanager
def atomic_file(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent,
                                     newline="", delete=False) as tmp:
        try:
            yield tmp
            tmp.flush()
            os.fsync(tmp.fileno())
            tmp.close()
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def save_json(path, data):
    with atomic_file(path) as f:
        json.dump(data, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write("\n")


def write_trace(path, ids, params, samples, unwrapped):
    with atomic_file(path) as f:
        writer = csv.writer(f)
        writer.writerow(["monotonic_ns", *(f"ID{i}" for i in ids), "unwrapped_ticks", "q_rad"])
        for (stamp, raw), u in zip(samples, unwrapped, strict=True):
            writer.writerow([stamp, *raw, u, angle_at_unwrapped(params, u)])


def capture_reference(source, description):
    say(f"\n{description}。七轴停稳后按 Enter 记录，q + Enter 退出。")
    window = deque()
    pending = False
    for ts, raw in source:
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line or line.strip().lower() == "q":
                raise KeyboardInterrupt
            pending = not line.strip()
            if pending:
                say("等待七轴同时停稳…")
        if (len(raw) != len(JOINTS) or any(x is None or not 0 <= x < PERIOD for x in raw)
                or not 0 <= time.monotonic_ns() - ts <= MAX_GAP_NS):
            window.clear()
            continue
        if window and not 0 < ts - window[-1][0] <= MAX_GAP_NS:
            window.clear()
        window.append((ts, raw))
        while len(window) > 8 and ts - window[1][0] >= STILL_NS:
            window.popleft()
        if pending and all(stable_endpoint(window, i) is not None for i in range(len(JOINTS))):
            say(f"已记录 J1–J7 编码值 {list(raw)}")
            return list(raw)
    raise RuntimeError("参考姿态尚未记录，采集进程已结束")


def record_references(args):
    profile = load_profile(args.output)
    order = ",".join(map(str, profile["ids"]))
    if ((args.port is not None and args.port != profile["port"])
            or (args.ids is not None and args.ids != order)):
        raise ValueError("参考姿态须使用本轮端点标定的串口和 ID 顺序")
    output = args.output.with_name("viewer.json")
    # Retain axis reversals and gains when an operator remeasures the four poses.
    source_settings = output if output.is_file() else DEFAULT_SETTINGS
    config = json.loads(source_settings.read_text())
    reversals(source_settings)
    settings = config["follow"]
    settings.update(session=profile["session"], ids=profile["ids"])
    poses = (("fold", "收起主动臂至日常收拢的基准姿态"),
             ("reach", "将主动臂向前伸至常用的伸手姿态"),
             ("near", "在近处工作点，将握持端放到触桌姿态"),
             ("far", "在更远的工作点，将握持端放到触桌姿态"))
    say(f"采集本机参考姿态，串口 {profile['port']}，J1–J7 对应 ID {order}。")
    with reader(args.monitor, profile["port"], order) as (_, frames):
        for name, description in poses:
            settings[name + "_raw"] = capture_reference(frames, description)
    # Check both the visualization and the teleoperation shoulder curves before commit.
    FollowMap(profile, settings)
    FollowMap(profile, table_follow_settings(settings))
    save_json(output, config)
    say(f"四个参考姿态已保存至 {output}，可启动播放器逐轴核对方向。")


def run(args):
    output = args.output.absolute()
    partial = output.with_suffix(".partial.json")
    order = DEFAULT_IDS
    if args.resume:
        if not partial.is_file():
            raise ValueError("没有已保存的进度，请去掉 --resume 从 J1 开始")
        profile = json.loads(partial.read_text())
        datetime.strptime(profile["session"], SESSION_FORMAT)
        order = profile["ids"]
    port = args.port
    if port is None:
        if args.resume:
            port = profile["port"]
        elif output.is_file():
            port = json.loads(output.read_text())["port"]
        else:
            raise ValueError("首次标定请用 --port 指定主动臂的 /dev/serial/by-id/ 路径")
    with reader(args.monitor, port, args.ids or ",".join(map(str, order))) as (ids, source):
        base = dict(version=1, reference=REFERENCE, encoder_period=PERIOD, port=port,
                    ids=list(ids))
        if args.resume:
            if any(profile.get(k) != v for k, v in base.items()):
                raise ValueError("设备、ID 或右臂基准与上次不同，请重新标定")
            check_saved(profile, output)
        else:
            session = datetime.now(timezone.utc).strftime(SESSION_FORMAT)
            profile = dict(base, session=session, joints={})
        directory = output.parent / (output.stem + "_runs") / profile["session"]
        joints = profile["joints"]
        say("主动臂标定  |  J1 底座 → J7 末端  |  每轴先下限，再上限")
        say("关节绑定  " + "  ".join(f"{j.name}→ID{i}" for j, i in zip(JOINTS, ids)))
        say("只需当前关节到达止挡并停稳，其他关节可以自由活动。")
        say("右手拇指指向局部正轴，四指弯曲方向为正。")
        say("上下左右仅适用于原标定观察视角。不要根据计数增减判断转向。")
        say("Enter 记录  ·  r + Enter 重做当前轴  ·  b + Enter 回上一轴  ·  Ctrl+C 退出")
        while len(joints) < len(JOINTS):
            joint = JOINTS[len(joints)]
            try:
                params, samples, unwrapped = capture(joint, ids, source)
            except Retry as error:
                say(f"\n{error}。重做 {joint.name}，之前完成的关节保留。")
                continue
            except Back:
                if joints:
                    name, _ = joints.popitem()
                    save_json(partial, profile)
                    say(f"返回 {name}。")
                continue
            trace = directory / (joint.name + ".csv")
            write_trace(trace, ids, params, samples, unwrapped)
            params["trace"] = str(trace.relative_to(output.parent))
            joints[joint.name] = params
            check_saved(profile, output)
            if len(joints) < len(JOINTS):
                save_json(partial, profile)
            say(f"\n✓ {joint.name} 已标定  ID{params['servo_id']}  "
                f"{params['lower_raw']} → {params['upper_raw']}  "
                f"行程 {params['delta_ticks']:+d} ticks  "
                f"{'跨零' if params['crossed_zero'] else '未跨零'}  共 {len(samples)} 帧")

    profile["completed_utc"] = datetime.now(timezone.utc).isoformat()
    save_json(directory / "calibration.json", profile)
    # Complete the short commit even if Ctrl+C arrives between replace and cleanup.
    previous_handler = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        save_json(output, profile)
        partial.unlink(missing_ok=True)
    finally:
        signal.signal(signal.SIGINT, previous_handler)
    say(f"\n七轴标定完成。参数已保存到 {output}\n完整行程保存在 {directory}")
    say("下一步运行 ./scripts/calibrate_controller_arm.sh --references 记录四个参考姿态。")


def main():
    parser = argparse.ArgumentParser(description="主动臂逐轴标定，按两次 Enter 分别记录下限和上限。")
    parser.add_argument("--monitor", type=Path, default=HERE / "build/controller_arm_monitor",
                        help=argparse.SUPPRESS)
    parser.add_argument("--port", help="主动臂串口，首次标定必须指定；已有标定时沿用记录值")
    parser.add_argument("--ids", help="按 J1 到 J7 的顺序指定舵机 ID，默认 1,2,3,4,5,6,7。续标沿用已保存的顺序")
    parser.add_argument("--output", type=Path, default=HERE / "config/calibration.json",
                        help="最终参数文件，默认 Controller_Arm/config/calibration.json")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--resume", action="store_true", help="从上次已完成的关节继续")
    mode.add_argument("--references", action="store_true", help="端点完成后采集收起、伸手、近处和远处触桌姿态")
    args = parser.parse_args()
    try:
        if args.references:
            record_references(args)
        else:
            run(args)
    except KeyboardInterrupt:
        say("\n已退出。参考姿态未更新。" if args.references else "\n已退出。若已保存部分进度，可用 --resume 继续。")
        return 130
    except (OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
        print(f"标定中止，{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
