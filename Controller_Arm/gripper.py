"""Leader gripper control. Positive effort closes the two jaws (newtons)."""
import math

STROKE_M = 0.044                  # SDK opening coordinate
GAP_TRAVEL_M = 2 * 0.041         # two opposing prismatic joints in the URDF
GAP_RATIO = GAP_TRAVEL_M / STROKE_M
JOINT_NAME = "gripper_closure"
GAP_SPEED_M_S = 0.040            # total opening between jaws, both directions
STROKE_M_PER_RAD = 0.00816326
OPEN_STOP_M = 5.38 * STROKE_M_PER_RAD  # SDK output-shaft travel in the encoder coordinate
FORCE_LIMIT_N = 1.0
# Model equivalent, not a force measurement. See gripper_force.hpp.
N_PER_COUNT = 25 / (2560 * STROKE_M_PER_RAD * GAP_RATIO)


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


OUTPUT_NM_PER_COUNT = 25 / 2560  # M4010 reduction and HG rotor torque encoding
MAX_OUTPUT_NM = 0.78125  # twice the former 40-count peak, at the gearbox output
GRIP_OUTPUT_NM = 150 * OUTPUT_NM_PER_COUNT  # closing hold, gearbox output
CONTACT_DWELL_S = .15
GRIP_RAMP_S = .25
# The empty jaws repeatedly rebounded at 36.5 encoder mm on this rig.
# Keep the grasp boost clear of that region; this is not a jaw-zero calibration.
MIN_BOOST_GAP_MM = 37.5
JOG_SPEED_MM_S = GAP_SPEED_M_S * 1000
DIRECTION_NAMES = {-1: "闭合 Q", 1: "张开 W"}
PROGRESS_MM = 1.0  # jaw travel per observation window
MAX_MM = OPEN_STOP_M * GAP_RATIO * 1000
WINDOW_S = 0.8
# In the 17:04 empty-gripper trace, cutting effort at ~95 mm/s left
# another 7 mm of encoder travel. Include sampling latency in the estimate.
COAST_LOOKAHEAD_S = 0.10
# At rest near full opening, a fresh W pulse can restart the jaws before
# velocity feedback rises. Keep this much gap in reserve even at zero speed.
OPEN_RESERVE_MM = 3.0


class JogGrasp:
    def __init__(self, announce):
        self.announce = announce
        self.held = set()
        self.target = None
        self.force = 0.
        self.direction = 0
        self.blocked = False
        self.status = "准备好，按住 Q 闭合或 W 张开"
        self.last_gap = None
        self.last_time = None
        self.speed = 0.
        self.contact_since = None
        self.grip_since = None

    def pause(self):
        """Keep key state but never accumulate contact or velocity across an RX gap."""
        self.last_time = self.last_gap = self.contact_since = self.grip_since = None
        self.force = self.speed = 0.
        self.target = None
        if not self.blocked:
            self.direction = 0

    def message(self, text):
        self.status = text
        self.announce(text)

    def stop_press(self, reason):
        self.blocked = True
        self.message(f"{DIRECTION_NAMES[self.direction]} {reason}，撤力；松键可重试或反向")
        return 0

    def command(self, key, gap_mm, feedback_counts, now):
        if self.last_time is not None and now > self.last_time:
            dt = now - self.last_time
            measured = (gap_mm - self.last_gap) / dt
            self.speed += -math.expm1(-dt / .015) * (measured - self.speed)
        self.last_time, self.last_gap = now, gap_mm
        changed = key != self.direction
        if changed:
            self.direction = key
            self.blocked = False
            self.contact_since = self.grip_since = None
            self.furthest = gap_mm
            self.start_gap = gap_mm
            self.start = now
            if not key:
                self.message(f"松键或双键，撤力，开度 {gap_mm:.2f} mm")
        if not key or self.blocked:
            return 0

        room = MAX_MM - gap_mm if key > 0 else gap_mm
        if room <= .001:
            return self.stop_press(f"编码器开度 {gap_mm:.2f} mm 已到模型端点")
        if key > 0 and room <= OPEN_RESERVE_MM:
            return self.stop_press(f"距张开端点 {room:.2f} mm，已进入 {OPEN_RESERVE_MM:g} mm 撤力区")
        if room <= key * self.speed * COAST_LOOKAHEAD_S:
            return self.stop_press(f"距模型端点 {room:.2f} mm，按当前速度预留滑行距离")
        if changed:
            self.press_gap = gap_mm
            self.message(f"{DIRECTION_NAMES[key]}，开度 {gap_mm:.2f} mm")
        advance = key * (self.furthest - self.press_gap)
        if self.grip_since is not None:
            # Compression can change the encoder reading. If the jaws resume
            # travel, return to the jog controller instead of chasing a lost object.
            if (gap_mm > MIN_BOOST_GAP_MM and abs(self.speed) <= 4.
                    and abs(gap_mm - self.grip_gap) < PROGRESS_MM):
                blend = min(1., (now - self.grip_since) / GRIP_RAMP_S)
                torque = MAX_OUTPUT_NM + blend * (GRIP_OUTPUT_NM - MAX_OUTPUT_NM)
                return -round(torque / OUTPUT_NM_PER_COUNT)
            self.grip_since = self.contact_since = None
            self.furthest = self.press_gap = self.start_gap = gap_mm
            self.start = now
            advance = 0.
            self.message("夹持中开度变化，恢复闭合行程控制")
        reversal = key * (self.furthest - gap_mm)
        if advance >= PROGRESS_MM and reversal > .3:
            return self.stop_press(f"运动后编码器从 {self.furthest:.2f} mm 回退 {reversal:.3f} mm")
        if reversal < 0:
            self.furthest = gap_mm

        loaded = -feedback_counts * OUTPUT_NM_PER_COUNT >= .75 * MAX_OUTPUT_NM
        contact = (key == -1 and advance >= PROGRESS_MM and gap_mm > MIN_BOOST_GAP_MM
                   and abs(self.speed) < 2. and loaded)
        if contact:
            if self.contact_since is None:
                self.contact_since = now
            if now - self.contact_since >= CONTACT_DWELL_S:
                self.grip_since = now
                self.grip_gap = gap_mm
                self.message(f"闭合受阻，按住 Q 夹持，输出轴力矩渐增至 {GRIP_OUTPUT_NM:.3f} N·m")
                return -round(MAX_OUTPUT_NM / OUTPUT_NM_PER_COUNT)
        else:
            self.contact_since = None

        if now - self.start >= WINDOW_S:
            if not contact and key * (gap_mm - self.start_gap) < PROGRESS_MM:
                return self.stop_press(f"夹爪连续 {WINDOW_S} 秒无足够进展")
            self.start_gap = gap_mm
            self.start = now

        # Full starting torque at rest. Taper effort as the jaws accelerate,
        # so that breaking static friction does not launch them at full torque.
        along_speed = key * self.speed
        fraction = max(0., min(1., 1. - along_speed / JOG_SPEED_MM_S))
        return key * round(MAX_OUTPUT_NM * fraction / OUTPUT_NM_PER_COUNT)

    def key(self, name, down):
        if name in ("q", "w"):
            if down:
                self.held.add(name)
            else:
                self.held.discard(name)

    def step_feedback(self, stroke, sdk_tau, stamp):
        """Convert calibrated ROS feedback to jaw mm and HG motor counts.
        Publish effort in model newtons (closing positive) alongside measured closure.
        """
        if not all(map(math.isfinite, (stroke, sdk_tau, stamp))):
            raise ValueError("夹爪反馈无效")
        if self.last_time is not None and stamp < self.last_time:
            raise ValueError("夹爪采样时间倒退")
        direction = int("w" in self.held) - int("q" in self.held)
        counts = self.command(direction, stroke * GAP_RATIO * 1000,
                              sdk_tau / (STROKE_M_PER_RAD * OUTPUT_NM_PER_COUNT), stamp)
        self.target = clamp(GAP_TRAVEL_M - stroke * GAP_RATIO, 0., GAP_TRAVEL_M)
        self.force = -counts * N_PER_COUNT
        return self.force


class GripperPID:
    """Position PID on total jaw travel. Derivative uses measured velocity."""
    kp = 20.0   # N/m of total closure
    ki = 8.0    # N/(m s)
    kd = 1.5    # N s/m
    # Additional starting effort in the empty-gripper trial, in jaw coordinates.
    start_assist_n = 5.5
    assist_fade_speed_m_s = 0.020
    assist_time_s = 0.080

    def __init__(self, travel_test=False):
        self.travel_test = travel_test
        self.target = None
        self.integral = self.force = 0.
        self.held = set()
        self.direction = 0
        self.assist_n = 0.

    def pause(self):
        self.target = None
        self.direction = 0
        self.assist_n = self.integral = self.force = 0.

    def key(self, key, down):
        if key in ('q', 'w'):
            if down:
                self.held.add(key)
            else:
                self.held.discard(key)

    def step(self, stroke, speed, dt):
        if not all(map(math.isfinite, (stroke, speed, dt))) or dt < 0:
            raise ValueError("夹爪反馈或采样周期无效")
        closure = GAP_TRAVEL_M - GAP_RATIO * stroke
        direction = int('q' in self.held) - int('w' in self.held)
        if direction != self.direction:
            # Discard any outstanding travel, including error accumulated on contact.
            self.target = clamp(closure, 0., GAP_TRAVEL_M)
            self.assist_n = self.integral = self.force = 0.
            self.direction = direction
        open_stop = OPEN_STOP_M if self.travel_test else STROKE_M
        if (direction > 0 and stroke <= 0.) or (direction < 0 and stroke >= open_stop):
            self.target = clamp(closure, 0., GAP_TRAVEL_M)
            self.assist_n = self.integral = self.force = 0.
            return 0.
        if self.target is None or dt == 0:
            return self.force
        rate = direction * GAP_SPEED_M_S
        previous_target = self.target
        self.target = clamp(self.target + rate * dt, 0., GAP_TRAVEL_M)
        error = self.target - closure
        # One M4010 effort count drives unloaded travel in the requested direction.
        # Feedback corrects velocity/position error, including persistent contact.
        demand = direction * N_PER_COUNT + self.kp * error + self.kd * (rate + GAP_RATIO * speed)
        if self.travel_test:
            # Integrate during the commanded stroke. Holding a key after the
            # reference reaches its endpoint must not wind up a stalled gripper.
            if self.target != previous_target:
                self.integral += self.ki * error * abs(self.target - previous_target) / GAP_SPEED_M_S
            if direction:
                # Positive speed here means the jaws are moving as requested.
                along_m_s = -direction * speed * GAP_RATIO
                low_speed = clamp(1. - along_m_s / self.assist_fade_speed_m_s, 0., 1.)
                blend = -math.expm1(-dt / self.assist_time_s)
                self.assist_n += blend * (self.start_assist_n * low_speed - self.assist_n)
            self.force = demand + self.integral + direction * self.assist_n
            if (stroke <= 0. and self.force > 0.) or (stroke >= OPEN_STOP_M and self.force < 0.):
                self.assist_n = self.integral = self.force = 0.
            return self.force
        previous = demand + self.integral
        if (error > 0 and previous < FORCE_LIMIT_N) or (error < 0 and previous > -FORCE_LIMIT_N):
            self.integral = clamp(self.integral + self.ki * error * dt, -FORCE_LIMIT_N, FORCE_LIMIT_N)
        self.force = clamp(demand + self.integral, -FORCE_LIMIT_N, FORCE_LIMIT_N)
        return self.force


class SimulatedGripper:
    """Damped stroke response to the M4010's quantized effort, with rigid stops."""
    def __init__(self, minimum_gap_m=0., travel_test=False, *, grasp=False):
        if not 0 <= minimum_gap_m <= GAP_TRAVEL_M:
            raise ValueError("模拟阻挡开度必须在 0 至 82 mm 内")
        self.minimum = minimum_gap_m / GAP_RATIO
        self.stroke = max(self.minimum, STROKE_M / 2)
        self.speed = self.applied_force = 0.
        self.pid = JogGrasp(lambda _: None) if grasp else GripperPID(travel_test)
        self.elapsed = 0.

    def step(self, dt):
        if isinstance(self.pid, JogGrasp):
            self.elapsed += dt
            sdk_tau = -self.applied_force * GAP_RATIO * STROKE_M_PER_RAD**2
            force = self.pid.step_feedback(self.stroke, sdk_tau, self.elapsed)
            self.applied_force = force
            # Same unloaded response scale as the standalone gripper simulator.
            target_speed = -force / N_PER_COUNT / (1000 * GAP_RATIO)
            self.speed += -math.expm1(-dt / .03) * (target_speed - self.speed)
        else:
            force = self.pid.step(self.stroke, self.speed, dt)
            self.applied_force = math.trunc(force / N_PER_COUNT) * N_PER_COUNT
            self.speed += (-self.applied_force - 30. * self.speed) * dt / .5
        desired = self.stroke + self.speed * dt
        self.stroke = clamp(desired, self.minimum, STROKE_M)
        if self.stroke != desired:
            self.speed = 0.
