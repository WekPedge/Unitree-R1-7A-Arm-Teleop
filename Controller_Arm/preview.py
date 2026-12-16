"""Read-only inputs and kinematic preview. No robot command interfaces."""

from bisect import bisect_right
from contextlib import contextmanager
import csv
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import threading
import time

from leader_mapping import (JOINTS, MAX_GAP_NS, NOISE, PERIOD, REFERENCE,
                            angle_at_unwrapped, check_saved, step)
from leader_stream import reader

HERE = Path(__file__).resolve().parent
CALIBRATION = HERE / "config/calibration.json"
SETTINGS = HERE / "config/viewer.json"
DEFAULT_SETTINGS = HERE / "config/viewer.defaults.json"
NAMES = tuple(j.name for j in JOINTS)
REFERENCES = {"fold": "收起", "reach": "伸手", "near": "近处触地", "far": "远处触地"}


def load_profile(path=CALIBRATION):
    profile = json.loads(path.read_text())
    ids = profile["ids"]
    if (profile["version"] != 1 or profile["reference"] != REFERENCE
            or profile["encoder_period"] != PERIOD or len(ids) != 7 or len(set(ids)) != 7
            or any(type(i) is not int or not 0 <= i <= 253 for i in ids)
            or tuple(profile["joints"]) != NAMES):
        raise ValueError("需要本机右臂完整的七轴标定文件")
    check_saved(profile)
    return profile


def reversals(path=SETTINGS):
    source = DEFAULT_SETTINGS if path == SETTINGS and not path.exists() else path
    names = json.loads(source.read_text())["reverse_joints"]
    if not isinstance(names, list) or any(name not in NAMES for name in names):
        raise ValueError("reverse_joints 必须是 J1 至 J7 中的关节名列表")
    return set(names)


@dataclass(frozen=True)
class Pose:
    stamp: int
    raw: tuple
    angles: tuple
    overrun: tuple
    unwrapped: tuple

    def targets(self, reverse, *, open_fraction=.5):
        # Exchange calibrated endpoints, including asymmetric J2, J3 and J4.
        return tuple(max(j.lo, min(j.hi, j.lo + j.hi - q)) if j.name in reverse else q
                     for j, q in zip(JOINTS, self.angles, strict=True))


class PreviewMap:
    """Keep the full measured arc even if it exceeds 180 degrees.

    Only this display can saturate an out-of-arc sample. The SDK's map_raw
    continues to reject it. Follow the same endpoint until the user turns back.
    """

    def __init__(self, profile):
        self.params = [profile["joints"][name] for name in NAMES]
        self.previous = None
        self.unwrapped = None

    def update(self, stamp, raw):
        if len(raw) != 7 or any(r is None or not 0 <= r < PERIOD for r in raw):
            return None
        old = self.previous
        if old and stamp <= old.stamp:
            return None
        if old is None or stamp - old.stamp > MAX_GAP_NS:
            # Choose the equivalent tick nearest the *whole* calibrated interval.
            u = []
            for p, r in zip(self.params, raw):
                midpoint = (p["lower_unwrapped"] + p["upper_unwrapped"]) / 2
                u.append(r + PERIOD * round((midpoint - r) / PERIOD))
        else:
            increments = [step(a, b) for a, b in zip(old.raw, raw)]
            if any(abs(x) > 512 for x in increments):
                return None
            u = [a + b for a, b in zip(self.unwrapped, increments)]
        angles, overrun = [], []
        for p, x in zip(self.params, u):
            distance = p["direction"] * (x - p["lower_raw"])
            error = distance - max(0, min(abs(p["delta_ticks"]), distance))
            overrun.append(error if abs(error) > NOISE else 0)
            angles.append(angle_at_unwrapped(p, x))
        self.unwrapped = u
        self.previous = Pose(stamp, raw, tuple(angles), tuple(overrun), tuple(u))
        return self.previous


class FollowMap:
    """Track encoder rotation relative to the known folded pose, before reversals."""

    def __init__(self, profile, settings=None):
        if settings is None:
            settings = json.loads(SETTINGS.read_text())["follow"]
        if settings["session"] != profile["session"] or settings["ids"] != profile["ids"]:
            raise ValueError("参考姿态与标定批次或舵机顺序不符")
        self.references = {}
        for name in REFERENCES:
            if name in ("near", "far") and name + "_raw" not in settings:
                continue  # Prior settings may predate the two table measurements.
            raw = tuple(settings[name + "_raw"])
            if len(raw) != 7 or any(type(x) is not int or not 0 <= x < PERIOD for x in raw):
                raise ValueError(f"{name} 需要七个单圈编码值")
            # Locate each independent sample on its calibrated branch, even at startup.
            self.references[name] = PreviewMap(profile).update(1, raw)
        self.directions = tuple(profile["joints"][n]["direction"] for n in NAMES)
        self.defaults = tuple(settings["gains"])
        if len(self.defaults) != 7 or any(type(g) not in (int, float) or not .1 <= g <= 3
                                          for g in self.defaults):
            raise ValueError("跟随增益需要七个 0.10 到 3.00 之间的数")
        self.gains = list(self.defaults)
        # Calibrate the shoulder at both measured contacts. Use unfolded ticks
        # so the trim returns continuously to zero past the 4095 -> 0 crossing.
        self.j2_curve = []
        trim = settings.get("j2_trim_deg")
        if trim is not None:
            start = self.references["fold"].unwrapped[1]
            direction = self.directions[1]
            self.j2_curve.append((0, 0.))
            for name in ("near", "far"):
                ticks = direction * (self.references[name].unwrapped[1] - start)
                self.j2_curve.append((ticks, math.radians(trim[name])))
            end = profile["joints"]["J2"]["upper_unwrapped"]
            self.j2_curve.append((direction * (end - start), 0.))
            for (a, qa), (b, qb) in zip(self.j2_curve, self.j2_curve[1:]):
                if b <= a or not math.isfinite(qb) or (b - a) * math.tau / PERIOD + qb <= qa:
                    raise ValueError("J2 触地修正需要按收起、近点、远点、上限单调递增")
        floor_mm = settings.get("min_finger_z_mm")
        if floor_mm is not None and (type(floor_mm) not in (int, float) or not math.isfinite(floor_mm)):
            raise ValueError("min_finger_z_mm 必须是有限的毫米数值")
        self.min_finger_z = None if floor_mm is None else floor_mm / 1000

    def apply(self, pose, *, trim_shoulder=True):
        # Use the accumulated ticks, never a shortest-path difference between poses.
        # Only the output is clipped. The measured fold exceeds the old J4/J6 stops.
        fold = self.references["fold"]
        angles, overrun = [], []
        for i, j in enumerate(JOINTS):
            scale = self.gains[i] * math.tau / PERIOD
            ticks = self.directions[i] * (pose.unwrapped[i] - fold.unwrapped[i])
            target = fold.angles[i] + ticks * scale
            if trim_shoulder and j.name == "J2":
                for (a, qa), (b, qb) in zip(self.j2_curve, self.j2_curve[1:]):
                    if a <= ticks <= b:
                        target += self.gains[i] * (qa + (qb - qa) * (ticks - a) / (b - a))
                        break
            q = max(j.lo, min(j.hi, target))
            extra = round((target - q) / scale)
            angles.append(q)
            overrun.append(extra if abs(extra) > NOISE else 0)
        return replace(pose, angles=tuple(angles), overrun=tuple(overrun))


def table_follow_settings(settings):
    """Preserve the calibrated horizontal reach and wrist orientation of teleoperation."""
    result = dict(settings, min_finger_z_mm=None)
    trim = settings.get("j2_trim_deg")
    if trim is not None:
        result["j2_trim_deg"] = {**trim, "near": trim["near"] + 4.86, "far": trim["far"] + 3.88}
    return result


def load_follow(profile, path=SETTINGS):
    if not path.exists():
        return None
    settings = json.loads(path.read_text()).get("follow")
    if not settings or settings["session"] != profile["session"] or settings["ids"] != profile["ids"]:
        return None
    return FollowMap(profile, settings)


class Live:
    """The UI only reads the newest immutable pose. Acquisition never waits for GL."""

    def __init__(self, profile):
        self.mapper = PreviewMap(profile)
        self.pose = None
        self.error = ""
        self.count = 0
        self.rate = 0.
        self.bad = 0
        self.stop = threading.Event()

    def consume(self, source):
        first, count = None, 0
        try:
            for stamp, raw in source:
                if self.stop.is_set():
                    break
                if time.monotonic_ns() - stamp > MAX_GAP_NS:
                    self.bad += 1
                    continue
                pose = self.mapper.update(stamp, raw)
                if pose is None:
                    self.bad += 1
                    continue
                self.pose = pose
                self.count += 1
                if first is None:
                    first = stamp
                count += 1
                if stamp - first >= 500_000_000:
                    self.rate = (count - 1) * 1e9 / (stamp - first)
                    first, count = stamp, 1
        except (RuntimeError, ValueError, OSError) as error:
            if not self.stop.is_set():
                self.error = str(error)
                print(f"连接中断，已冻结画面。{error}", flush=True)

    def snapshot(self, now):
        pose = self.pose
        if self.error:
            return pose, "连接中断 · 已冻结"
        if pose is None:
            return None, "等待七轴有效读数"
        if now - pose.stamp > MAX_GAP_NS:
            return pose, "数据超时 · 已冻结"
        return pose, ""


class Replay:
    """Play a recorded seven-channel sweep forwards and backwards without a serial port."""

    def __init__(self, profile, folder, name):
        path = folder / profile["joints"][name]["trace"]
        self.poses = []
        mapper = PreviewMap(profile)
        with path.open(newline="") as f:
            for row in csv.DictReader(f):
                raw = tuple(int(row[f"ID{i}"]) if row[f"ID{i}"] else None for i in profile["ids"])
                pose = mapper.update(int(row["monotonic_ns"]), raw)
                if pose:
                    self.poses.append(pose)
        if len(self.poses) < 2:
            raise ValueError(f"{path} 缺少完整的七轴轨迹")
        self.times = [p.stamp - self.poses[0].stamp for p in self.poses]
        self.duration = self.times[-1]
        self.rate = (len(self.poses) - 1) * 1e9 / self.duration
        self.start = None

    def snapshot(self, now):
        if self.start is None:
            self.start = now
        t = (now - self.start) % (2 * self.duration)
        t = min(t, 2 * self.duration - t)
        return self.poses[bisect_right(self.times, t) - 1], ""


class Reference:
    """Hold a measured pose for offline comparisons without opening a serial device."""

    rate = 0

    def __init__(self, pose):
        self.pose = pose

    def snapshot(self, now):
        return self.pose, ""


@contextmanager
def input_source(profile, args, follow=None):
    if args.reference:
        if follow is None or args.reference not in follow.references:
            raise ValueError("参考姿态与当前标定不匹配，请检查 config/viewer.json")
        yield Reference(follow.references[args.reference])
        return
    if args.replay:
        yield Replay(profile, args.calibration.parent, args.replay)
        return
    live = Live(profile)
    order = ",".join(map(str, profile["ids"]))
    with reader(HERE / "build/controller_arm_monitor", args.port or profile["port"], order) as (_, source):
        worker = threading.Thread(target=live.consume, args=(source,), daemon=True)
        worker.start()
        try:
            yield live
        finally:
            live.stop.set()
            worker.join(timeout=1)
