"""Verify feedback holds using the installed driver, terminal node and teleop bridge.

Build drivers and Terminal_Control first. From the project root run

    source drivers/install/setup.bash
    /usr/bin/python3 -B Terminal_Control/tests/verify_feedback_recovery.py

Pass case names (e.g. scheduler controller) to run a subset. The simulation uses
an in-memory arm, synthetic leader angles, private ROS endpoints and no serial ports.
"""
from contextlib import ExitStack, contextmanager
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import tempfile
import threading
import time

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'Controller_Arm'))

import follow
import rclpy
from rclpy.qos import qos_profile_sensor_data
from r1_arm_driver.msg import JointCommand, JointFeedback
from r1_arm_driver.srv import Transition
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

DRIVER = ROOT / 'drivers/install/r1_arm_driver/lib/r1_arm_driver/arm_driver'
ENDPOINTS = ('transition', 'leader/target', 'command', 'applied_command', 'feedback',
             'cartesian/pose', 'cartesian/status', 'cartesian/freeze', 'cartesian/unload_gravity')
RECOVER = ('j6', 'scheduler', 'controller', 'interrupted', 'delayed_rx')
FAULT = ('long', 'motor')
CASES = RECOVER + FAULT + ('leader', 'leader_settling', 'enter')


@contextmanager
def process(binary, remap, *args):
    proc = subprocess.Popen([binary, '--ros-args', *remap, *args], start_new_session=True)
    try:
        yield proc
    finally:
        proc.send_signal(signal.SIGCONT)
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def stamp(msg):
    return msg.stamp.sec + msg.stamp.nanosec * 1e-9


class SyntheticLeader(follow.Leader):
    """Supply already mapped angles, retaining the real timestamp/stale-frame check."""
    def __init__(self):
        self.latest = self.error = None
        self.active = True
        self.goal = [1.4, .32, 0., -.32, 0., 0., 0.]

    def sample(self):
        now = time.monotonic_ns()
        if self.active and (self.latest is None or now - self.latest[0] >= 5_000_000):
            self.latest = now, tuple(self.goal)
        return super().sample()


class Probe(follow.Session):
    def __init__(self, node):
        self.states, self.samples, self.applied = [], [], []
        self.relay = None
        self.block_rx = False
        super().__init__(node, SyntheticLeader(), threading.Event())
        self.gripper = follow.JogGrasp(lambda _: None)
        self.pub = node.create_publisher(JointState, follow.TARGET, qos_profile_sensor_data)
        node.create_subscription(JointCommand, '/r1_arm/applied_command', self.applied.append, 32)

    def feedback(self, msg):
        super().feedback(msg)
        self.samples.append(msg)
        if self.relay is not None and not self.block_rx:
            self.relay.publish(msg)

    def controller_status(self, msg):
        super().controller_status(msg)
        self.states.append(self.status['state'])

    def action(self, name):
        return self.call(self.transition, Transition.Request(action=name), discovery_timeout=4.)

    def until(self, condition, detail, timeout=1.):
        """Advance one step per poll_keys, so the bridge continues servicing ROS."""
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError((detail, self.fb and self.fb.state, self.status))
            yield False

    def inject(self, name):
        future = self.transition.call_async(Transition.Request(action=name))
        yield from self.until(future.done, name)
        assert future.result().success, future.result().message

    def scenario(self, case, sim):
        yield from self.until(lambda: self.sent and self.applied and self.fb.state == 'CONTROL'
                              and self.status['state'] == 'TRACKING' and self.applied[-1].dq[0] > .2
                              and abs(self.fb.q[1] - .32) < .01 and abs(self.fb.q[3] + .32) < .01
                              and max(map(abs, self.applied[-1].tau[1:4])) > .05, 'moving', 7.)
        if case == 'scheduler':
            self.gripper.key('q', True)
            yield from self.until(lambda: self.applied[-1].tau[7] != 0., 'active gripper effort')
        self.samples.clear()
        self.states.clear()
        self.before = self.applied[-1]
        self.applied.clear()
        self.block_rx = case == 'delayed_rx'
        if case == 'scheduler':
            # Pause only the two children created here. The bridge control loop
            # also sleeps, reproducing a machine-wide scheduling gap.
            try:
                self.child.send_signal(signal.SIGSTOP)
                sim.send_signal(signal.SIGSTOP)
                time.sleep(.050)
            finally:
                sim.send_signal(signal.SIGCONT)
                self.child.send_signal(signal.SIGCONT)
        elif case == 'controller':
            # Keep the simulated driver and the bridge running throughout.
            try:
                self.child.send_signal(signal.SIGSTOP)
                wake = time.monotonic() + .050
                yield from self.until(lambda: time.monotonic() >= wake, 'controller wake')
            finally:
                self.child.send_signal(signal.SIGCONT)
        else:
            yield from self.inject('sim_drop_feedback_5')
        yield from self.until(lambda: self.fb.state == 'FEEDBACK_HOLD'
                              and 'FEEDBACK_HOLD' in self.states, 'temporary hold')
        self.leader.goal[0] = -.8  # Reverse the hand while paused. Old goals must not replay.
        self.gripper.key('q', False)
        if case == 'enter':
            yield True
        if case == 'leader':
            self.leader.active = False
        if case == 'leader_settling':
            yield from self.inject('sim_restore_feedback')
            yield from self.until(lambda: all(self.fb.fresh), 'feedback restored before hand loss')
            stop_at = time.monotonic() + .020
            yield from self.until(lambda: time.monotonic() >= stop_at, 'partial settle')
            self.leader.active = False
        if case == 'delayed_rx':
            # The controller only knows the old CONTROL state. The bus must
            # remain on support until it can acknowledge fresh feedback.
            yield from self.inject('sim_restore_feedback')
            yield from self.until(lambda: all(self.fb.fresh), 'driver restored before ROS')
            restore_at = time.monotonic() + .070
            yield from self.until(lambda: time.monotonic() >= restore_at, 'blocked feedback relay')
            assert self.fb.state == 'FEEDBACK_HOLD', 'unacknowledged stationary command released driver'
            self.block_rx = False
        if case == 'motor':
            yield from self.inject('sim_motor_fault_3')
        if case in ('j6', 'interrupted'):
            yield from self.until(lambda: not self.fb.fresh[5], 'J6 age crossing 40 ms')
            resume_at = time.monotonic() + .027
            yield from self.until(lambda: time.monotonic() >= resume_at, 'short gap')
            yield from self.inject('sim_restore_feedback')
        if case == 'interrupted':
            yield from self.until(lambda: all(self.fb.fresh), 'initial feedback restoration')
            yield from self.inject('sim_drop_feedback_5')
            yield from self.until(lambda: not self.fb.fresh[5], 'second J6 timeout')
            yield from self.inject('sim_restore_feedback')
        if case not in RECOVER:
            # A hard fault or a stale leader must interrupt Session.stream itself.
            yield from self.until(lambda: False, 'bridge failed to stop')
        yield from self.until(lambda: self.fb.state == 'CONTROL'
                              and self.status['state'] == 'TRACKING'
                              and self.applied[-1].dq[0] < -.15, 'tracking reversed target')
        yield True

    def wait(self, condition, detail):
        for _ in self.until(condition, detail):
            self.spin()

    def check_hold(self):
        held = [fb for fb in self.samples if fb.state == 'FEEDBACK_HOLD']
        assert len(held) >= 5, 'missing hold'
        start, end = stamp(held[0]), stamp(held[-1])
        commands = [cmd for cmd in self.applied if start + .003 < stamp(cmd) < end - .003]
        assert commands and all(not any(cmd.dq) and cmd.tau[7] == 0. for cmd in commands)
        assert all(max(map(abs, cmd.tau[1:4])) > .05 for cmd in commands), 'lost gravity'
        assert all(list(cmd.q[:7]) == list(commands[0].q[:7]) for cmd in commands), 'hold drift'
        assert abs(commands[0].q[0] - held[0].q[0]) < .003, 'hold pulled back to a stale pose'
        return start, end

    def check_timing(self, case):
        control, driver = self.status, json.loads(self.action('status'))
        for status, fields in (
            (control, ('tick_gap_ms', 'max_tick_gap_ms', 'feedback_hold_ms')),
            (driver, ('max_cycle_gap_ms', 'max_write_ms')),
        ):
            assert status['feedback_holds'] == status['feedback_resumes'] == 1, status
            assert all(math.isfinite(status[key]) and status[key] >= 0.
                       for key in (*fields, 'max_feedback_age_ms')), status
        if case == 'scheduler':
            assert driver['max_cycle_gap_ms'] >= 45. and control['max_tick_gap_ms'] >= 45.
        elif case == 'controller':
            assert control['max_tick_gap_ms'] >= 45. and driver['max_cycle_gap_ms'] < 40.
        else:
            assert driver['max_feedback_age_ms'] >= 40. and control['max_feedback_age_ms'] >= 40.
        print(f"peak driver cycle {driver['max_cycle_gap_ms']:.1f} ms, "
              f"control tick {control['max_tick_gap_ms']:.1f} ms, "
              f"driver feedback age {driver['max_feedback_age_ms']:.1f} ms")

    def verify(self, case, sim):
        flow = self.scenario(case, sim)
        try:
            self.stream(self.gripper, lambda: next(flow))
        except RuntimeError as exc:
            if case not in FAULT and not (case.startswith('leader') and '主动臂完整帧已过期' in str(exc)):
                raise
            print('expected interruption', exc, flush=True)
        else:
            assert case in RECOVER or case == 'enter', 'stream unexpectedly returned'
        if case == 'enter':
            # Exercise the same freeze service as the Enter handler, before RX recovers.
            self.call(self.freeze, Trigger.Request())
        if case in ('enter', 'leader'):
            self.action('sim_restore_feedback')
        if case in FAULT:
            self.wait(lambda: self.fb.state == 'FAULT_HOLD', 'hard fault latch')
            if case == 'motor':
                assert self.fb.error_code[3] == 8
                assert self.fb.fault_reason == 'feedback_unhealthy'
            else:
                assert self.fb.fault_reason == 'feedback_recovery_timeout'
                self.check_hold()
            self.action('sim_restore_feedback')
            start = time.monotonic()
            self.wait(lambda: time.monotonic() - start > .12, 'hard fault observation')
            assert self.fb.state == 'FAULT_HOLD' and not any(self.applied[-1].dq)
        elif case not in RECOVER:
            self.wait(lambda: self.status['frozen'] and self.status['state'] == 'FROZEN',
                      'manual/leader freeze')
            assert 'TRACKING' not in self.states[self.states.index('FEEDBACK_HOLD'):], 'premature restart'
            msg = JointState(name=list(follow.NAMES), position=self.leader.goal)
            start = len(self.applied)
            for _ in range(30):
                msg.header.stamp = self.node.get_clock().now().to_msg()
                self.pub.publish(msg)
                until = time.monotonic() + .005
                self.wait(lambda: time.monotonic() >= until, 'post-freeze observation')
            assert self.status['frozen'] and len(self.applied) > start + 10
            assert all(not any(cmd.dq) for cmd in self.applied[start + 5:]), 'unrequested restart'
        else:
            start, end = self.check_hold()
            assert not self.status['frozen'] and 'FAULT_HOLD' not in {m.state for m in self.samples}
            assert all(m.state != 'CONTROL' for m in self.samples if start < stamp(m) < end)
            resumed = next(m for m in self.samples if stamp(m) > end and m.state == 'CONTROL')
            last_bad = max((stamp(x) for x in self.samples if not all(x.fresh)), default=0.)
            fresh_since = next(m for m in self.samples if stamp(m) >= start and stamp(m) > last_bad)
            assert stamp(resumed) - stamp(fresh_since) >= .045, 'premature recovery'
            after = [cmd for cmd in self.applied if stamp(cmd) > end]
            assert after and max(cmd.dq[0] for cmd in after) <= 1e-6, 'old goal replayed'
            assert all(cmd.tau[7] == 0. for cmd in after), 'old gripper effort replayed'
            assert abs(after[0].q[0] - resumed.q[0]) < .005, 'position jump'
            limits = [math.radians(deg) + 1e-6 for deg in (25, 25, 25, 25, 35, 35, 35)]
            assert all(abs(dq) <= limit for cmd in after for dq, limit in zip(cmd.dq, limits))
            assert after[-1].q[0] < after[0].q[0], 'position reference did not reverse'
            print(f'hold {(end-start)*1000:.1f} ms, '
                  f'J1 velocity {self.before.dq[0]:+.3f} -> {after[-1].dq[0]:+.3f} rad/s')
            self.check_timing(case)
        assert self.action('stop') in ('HOLD', 'FAULT_HOLD')
        print(f'PASS {case}', flush=True)


def exercise(case):
    prefix = '/recovery_' + secrets.token_hex(8) + '/'
    remap = [arg for name in ENDPOINTS for arg in ('-r', '/r1_arm/' + name + ':=' + prefix + name)]
    # ROS graph count queries do not apply topic remaps in rclpy.
    follow.COMMAND, follow.TARGET = prefix + 'command', prefix + 'leader/target'
    with ExitStack() as stack:
        node = rclpy.create_node('recovery_probe', cli_args=['--ros-args', *remap])
        stack.callback(node.destroy_node)
        probe = Probe(node)
        assert probe.transition.service_name == prefix + 'transition'
        sim = stack.enter_context(process(DRIVER, remap, '-p', 'sim:=true'))
        assert probe.action('enable') == 'HOLD'
        assert probe.action('start') == 'WAITING_COMMAND'
        if case == 'delayed_rx':
            probe.relay = node.create_publisher(JointFeedback, prefix + 'relay', qos_profile_sensor_data)
            remap = [arg.replace('feedback:=' + prefix + 'feedback', 'feedback:=' + prefix + 'relay')
                     for arg in remap]
        probe.child = stack.enter_context(process(
            follow.NODE, remap, '--params-file', str(follow.LIMITS_FILE),
            '-p', f'leader_open_limit_n:={follow.MAX_OUTPUT_NM / follow.OUTPUT_NM_PER_COUNT * follow.N_PER_COUNT}',
            '-p', f'leader_close_limit_n:={follow.GRIP_OUTPUT_NM / follow.OUTPUT_NM_PER_COUNT * follow.N_PER_COUNT}',
            '-p', f'urdf_path:={follow.URDF}', '-p', 'leader_follow:=true'))
        probe.verify(case, sim)


if __name__ == '__main__':
    if not __debug__ or any(arg not in CASES for arg in sys.argv[1:]):
        raise SystemExit(f'Run without -O. Optional cases: {" ".join(CASES)}')
    with tempfile.TemporaryDirectory(prefix='teleop-recovery-') as run:
        os.environ.update(ROS_DOMAIN_ID=str(216 + secrets.randbelow(15)),
                          ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_STATIC_PEERS='',
                          ROS_HOME=run, ROS_LOG_DIR=run, TMPDIR=run,
                          FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
        rclpy.init(args=[])
        try:
            for name in sys.argv[1:] or CASES:
                exercise(name)
        finally:
            rclpy.shutdown()
