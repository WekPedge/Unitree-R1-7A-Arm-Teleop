"""Offline, timestamp-based alignment for one collector episode.

All input stamps are integer nanoseconds on the host system time base. Row
indices always point into the original camera CSVs, even after sorting. A
quality flag describes dataset timing only and never controls the robot.
"""
import csv
from pathlib import Path

import numpy as np


_NS = 1_000_000_000
_STAMP = {"stamp_ns": "i8"}
_CAMERA = {**_STAMP, "sequence": "i8"}
_LEADER = {**_STAMP, **{f"q{i}": "f8" for i in range(7)}}
_FEEDBACK = {
    **_STAMP, "state": "U32",
    **{f"rx{i}": "i8" for i in range(8)},
    **{f"q{i}": "f8" for i in range(8)},
    **{f"fresh{i}": "i1" for i in range(8)},
}


def _read(raw, name, fields):
    """Select by name so that extra diagnostics do not affect the schema."""
    path = raw / f"{name}.csv"
    try:
        with path.open(newline="", encoding="utf-8") as stream:
            reader = csv.reader(stream)
            header = next(reader, [])
            ids = [header.index(key) for key in fields]
            rows = (tuple(row[i] for i in ids) for row in reader if row)
            result = np.fromiter(rows, dtype=list(fields.items()))
    except (OSError, ValueError, IndexError, OverflowError) as exc:
        raise ValueError(f"读取 {path.name} 失败：{exc}") from exc
    if not len(result):
        raise ValueError(f"{path.name} 无采样")
    return result


def _nearest(stamps, query):
    """Sorted integer timestamps, preferring the earlier frame on a tie."""
    right = np.searchsorted(stamps, query).clip(0, len(stamps) - 1)
    left = np.maximum(0, right - 1)
    return np.where(abs(query - stamps[left]) <= abs(stamps[right] - query), left, right)


def _camera(raw, name, start_ns, stop_ns, warnings):
    table = _read(raw, name, _CAMERA)
    stamps = table["stamp_ns"]
    rows = np.flatnonzero((stamps >= start_ns) & (stamps < stop_ns))
    if not len(rows):
        raise ValueError(f"{name} 在录制时间段内没有图像")
    if np.any(np.diff(stamps[rows]) <= 0):
        warnings.append(f"{name} 帧时间戳出现重复或倒退")
        rows = rows[np.argsort(stamps[rows], kind="stable")]
    jumps = np.count_nonzero(np.diff(table["sequence"][rows]) % (1 << 32) != 1)
    if jumps:
        warnings.append(f"{name} 帧序号不连续 {jumps} 次")
    return stamps[rows], rows


def _joint_states(feedback, times, period, warnings):
    # A feedback message may contain old samples mixed with fresh ones.
    # Interpolate from each axis's own RX times, not the ROS publish time.
    values = np.empty((len(times), 8), dtype=np.float32)
    invalid = np.zeros(len(times), dtype=bool)
    for axis in range(8):
        rx = feedback[f"rx{axis}"]
        q = feedback[f"q{axis}"]
        rows = np.flatnonzero((feedback[f"fresh{axis}"] == 1) & (rx > 0) & np.isfinite(q))
        if not len(rows):
            raise ValueError(f"feedback.csv 第 {axis+1} 轴无有效反馈")
        stamps, first = np.unique(rx[rows], return_index=True)
        samples = q[rows[first]]
        # Subtract an integer origin before float conversion to retain ns precision.
        origin = stamps[0]
        values[:, axis] = np.interp(times - origin, stamps - origin, samples)
        right = np.searchsorted(stamps, times).clip(0, len(stamps)-1)
        left = np.maximum(0, right-1)
        missing = ((stamps[right] - stamps[left] > period) &
                   (times > stamps[left]) & (times < stamps[right]))
        missing |= (times < stamps[0] - period) | (times > stamps[-1] + period)
        if missing.any():
            # Retain a uniform timeline but never fabricate a smooth trajectory
            # through a gap longer than a training tick.
            values[missing, axis] = samples[_nearest(stamps, times[missing])]
            invalid |= missing
    if invalid.any():
        warnings.append(f"反馈缺口超过一帧，{invalid.sum()} 帧使用最近实测值")
    return values, invalid


def align(raw: Path, start_ns: int, stop_ns: int, fps: int = 30):
    """Build training arrays and JSON-compatible diagnostics, without writing files."""
    if not isinstance(fps, int) or fps <= 0 or stop_ns <= start_ns:
        raise ValueError("采样率必须为正整数，停止时间必须晚于开始时间")
    raw = Path(raw)
    warnings = []
    top, top_rows = _camera(raw, "top", start_ns, stop_ns, warnings)
    wrist, wrist_rows = _camera(raw, "wrist", start_ns, stop_ns, warnings)
    period = _NS // fps
    begin = max(top[0], wrist[0])
    end = min(top[-1], wrist[-1])
    # Even a short tap can contain just one pair, with nonidentical timestamps.
    n = 1 + max(0, int(end - begin)) * fps // _NS
    ticks = np.arange(n, dtype=np.int64)
    grid = begin + ticks * _NS // fps
    top_i = _nearest(top, grid)
    times = top[top_i]
    wrist_i = _nearest(wrist, times)
    wrist_times = wrist[wrist_i]
    skew = abs(wrist_times - times)
    invalid = (abs(grid - times) > period // 2) | (skew > period // 2)
    invalid[1:] |= (np.diff(times) <= 0) | (np.diff(wrist_times) <= 0)
    if invalid.any():
        warnings.append(f"双摄配对超出半帧或重复取帧 {invalid.sum()} 帧")

    fb = _read(raw, "feedback", _FEEDBACK)
    state, gaps = _joint_states(fb, times, period, warnings)
    invalid |= gaps
    within = (fb["stamp_ns"] >= start_ns) & (fb["stamp_ns"] < stop_ns)
    # Include pauses shorter than one training tick in the review report.
    paused = within & (fb["state"] != "CONTROL")
    if paused.any():
        modes = ", ".join(np.unique(fb["state"][paused]))
        warnings.append(f"驱动非 CONTROL 状态：{modes}，涉及 {paused.sum()} 条反馈")
        invalid[_nearest(times, fb["stamp_ns"][paused])] = True

    leader = _read(raw, "leader", _LEADER)
    leader = leader[np.argsort(leader["stamp_ns"], kind="stable")]
    pos = np.column_stack([leader[f"q{i}"] for i in range(7)])
    good = (leader["stamp_ns"] > 0) & np.isfinite(pos).all(axis=1)
    if not good.any():
        raise ValueError("leader.csv 无有效七轴目标")
    lt, pos = leader["stamp_ns"][good], pos[good]
    match = _nearest(lt, times)
    stale = abs(lt[match] - times) > period // 2
    if stale.any():
        invalid |= stale
        warnings.append(f"主动臂目标距观测超过半帧 {stale.sum()} 帧")

    intent = _read(raw, "intent", {**_STAMP, "intent": "i4"})
    intent = intent[np.argsort(intent["stamp_ns"], kind="stable")]
    if not np.isin(intent["intent"], [-1, 0, 1]).all():
        raise ValueError("intent.csv 夹爪动作必须为 -1、0 或 1")
    # The gripper action is a held command, not a position to interpolate.
    key = np.searchsorted(intent["stamp_ns"], times, side="right") - 1
    if (key < 0).any():
        raise ValueError("intent.csv 缺少录制开始时的夹爪意图")
    command = intent["intent"][key].copy()
    # A complete press and release can fit between adjacent observations.
    # Preserve that action on the observation immediately preceding the tap.
    # Never replace an active command or extend a normal held press.
    taps = 0
    for i in np.flatnonzero(intent["intent"][:-1]):
        row = np.searchsorted(times, intent["stamp_ns"][i]) - 1
        if (0 <= row < n - 1 and command[row] == 0
                and intent["stamp_ns"][i+1] <= times[row+1]
                and times[row+1] - times[row] <= 2 * period):
            command[row] = intent["intent"][i]
            taps += 1
    action = np.column_stack((pos[match], command)).astype(np.float32)
    arrays = dict(timestamp=ticks / fps, top_idx=top_rows[top_i], wrist_idx=wrist_rows[wrist_i],
                  top_ns=times, wrist_ns=wrist_times, leader_ns=lt[match],
                  state=state, action=action, valid=~invalid)
    percentiles = np.percentile(skew / 1e6, [50, 95, 100])
    stats = dict(frames=n, fps=fps, valid_frames=int((~invalid).sum()), warnings=warnings,
                 subframe_gripper_pulses=taps,
                 sync_ms=dict(zip(("p50", "p95", "max"), percentiles.tolist())),
                 raw_frames={"top": len(top), "wrist": len(wrist)},
                 first_top_ns=int(times[0]), last_top_ns=int(times[-1]))
    return arrays, stats
