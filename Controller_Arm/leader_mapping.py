"""Single-turn STS calibration against the locally measured R1-7A right arm."""

from dataclasses import dataclass
from statistics import median_low

PERIOD = 4096
MAX_GAP_NS = 100_000_000
STILL_NS = 120_000_000
NOISE = 8  # ticks, also the margin for clamping endpoint jitter
MIN_SPAN = 64
REFERENCE = "R1-7a-DEX1-R-2/right/2026-12-07"


@dataclass(frozen=True)
class Joint:
    name: str
    axis: str
    lower_hint: str
    upper_hint: str
    lo: float
    hi: float


# Local right-arm joint coordinates. The direction words apply only to the
# reference viewpoint from the physical mirror test. Never apply SDK offsets here.
JOINTS = (
    Joint("J1", "-Z", "左", "右", -2.685066, 2.685066),
    Joint("J2", "+X", "下", "上", 0.0, 3.117247),
    Joint("J3", "-Y", "左", "右", -3.455852, 0.313852),
    Joint("J4", "+X", "上", "下", -3.127956, 0.0),
    Joint("J5", "+Y", "左", "右", -2.245295, 2.245295),
    Joint("J6", "-X", "下", "上", -0.744775, 0.744775),
    Joint("J7", "+Z", "右", "左", -1.534505, 1.534505),
)


class Retry(ValueError):
    """Only the current sweep must be repeated."""


def step(a, b):
    """Signed directed increment between adjacent samples, never between endpoints."""
    return (b - a + PERIOD // 2) % PERIOD - PERIOD // 2


def stable_endpoint(window, index):
    """Check only the selected channel, even when other axes are moving."""
    if len(window) < 8 or window[-1][0] - window[0][0] < STILL_NS:
        return None
    anchor = window[0][1][index]
    differences = [step(anchor, row[index]) for _, row in window]
    if max(differences) - min(differences) > NOISE:
        return None
    return (anchor + median_low(differences)) % PERIOD


def angle_at_unwrapped(params, u):
    """Convert unwrapped ticks to follower radians, retaining J3 below -pi."""
    lo, hi = params["q_min_rad"], params["q_max_rad"]
    fraction = (u - params["lower_raw"]) / params["delta_ticks"]
    if fraction <= 0:
        return lo
    if fraction >= 1:
        return hi
    return lo + fraction * (hi - lo)


def map_raw(params, raw):
    """Locate a single-turn reading on the calibrated arc, including at restart."""
    if not 0 <= raw < PERIOD:
        raise ValueError("位置不是有效的单圈编码值")
    sign = params["direction"]
    span = abs(params["delta_ticks"])
    distance = sign * (raw - params["lower_raw"]) % PERIOD
    if distance >= PERIOD - NOISE:
        distance -= PERIOD
    if distance > span + NOISE:
        raise ValueError("当前位置超出已标定行程")
    return angle_at_unwrapped(params, params["lower_raw"] + sign * distance)


def fit_sweep(joint, ids, samples, lower, upper):
    """Fit the channel bound to this joint in J1..J7 order, never the largest motion."""
    if not samples:
        raise Retry("未采集到行程")
    index = JOINTS.index(joint)
    servo = ids[index]
    previous = u = lower
    previous_ns = None
    path = []
    for ts, raw in samples:
        if previous_ns is not None and not 0 < ts - previous_ns <= MAX_GAP_NS:
            raise Retry("采样中断，无法可靠判断是否过零")
        value = raw[index]
        inc = step(previous, value)
        if abs(inc) > 512:
            raise Retry(f"ID{servo} 单帧跳变 {inc} 个计数，请放慢速度")
        u += inc
        path.append(u)
        previous, previous_ns = value, ts

    a, b = lower, upper
    end = u + step(previous, b)
    delta = end - a
    if abs(delta) < MIN_SPAN:
        raise Retry(f"ID{servo} 有效行程太小，请核对 {joint.name} 的 ID 和两个限位")
    if abs(delta) >= PERIOD - 2 * NOISE:
        raise Retry("行程接近或超过一圈，单圈读数无法唯一确定姿态，请检查实际止挡")
    margin = max(16, abs(delta) * 0.02)
    if min(path) < min(a, end) - margin or max(path) > max(a, end) + margin:
        raise Retry("行程越过已记录的端点，请在两个实际止挡处按 Enter")
    params = dict(servo_id=servo, axis=joint.axis, lower_raw=a, upper_raw=b,
                  lower_unwrapped=a, upper_unwrapped=end, delta_ticks=delta,
                  direction=1 if delta > 0 else -1, crossed_zero=not 0 <= end < PERIOD,
                  q_min_rad=joint.lo, q_max_rad=joint.hi,
                  rad_per_tick=(joint.hi - joint.lo) / delta,
                  sample_count=len(samples), duration_s=(samples[-1][0] - samples[0][0]) / 1e9)
    return params, path


def check_saved(profile, output=None):
    """Validate a profile, optionally requiring its original calibration logs."""
    joints = profile["joints"]
    if list(joints) != [j.name for j in JOINTS[:len(joints)]]:
        raise ValueError("进度文件中的关节顺序不正确")
    for index, joint in enumerate(JOINTS[:len(joints)]):
        p = joints[joint.name]
        if p["servo_id"] != profile["ids"][index]:
            raise ValueError(f"{joint.name} 已保存的 ID 与当前绑定不符，请核对 --ids 后重新标定")
        a, b = p["lower_raw"], p["upper_raw"]
        delta = p["delta_ticks"]
        if (p["axis"] != joint.axis or p["q_min_rad"] != joint.lo or p["q_max_rad"] != joint.hi
                or not MIN_SPAN <= abs(delta) < PERIOD - 2 * NOISE or (a + delta) % PERIOD != b
                or p["lower_unwrapped"] != a or p["upper_unwrapped"] != a + delta
                or p["direction"] != (1 if delta > 0 else -1)
                or p["rad_per_tick"] != (joint.hi - joint.lo) / delta
                or map_raw(p, a) != joint.lo or map_raw(p, b) != joint.hi):
            raise ValueError(f"{joint.name} 标定参数不完整")
        if output is not None:
            trace = f"{output.stem}_runs/{profile['session']}/{joint.name}.csv"
            if p["trace"] != trace or not (output.parent / trace).is_file():
                raise ValueError(f"{joint.name} 行程文件不完整")
