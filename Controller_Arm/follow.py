"""Seven-axis leader bridge. Only the terminal controller publishes motor commands."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time

import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from r1_arm_driver.msg import JointFeedback
from r1_arm_driver.srv import Transition
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from gripper import (GRIP_OUTPUT_NM, MAX_OUTPUT_NM, N_PER_COUNT, OUTPUT_NM_PER_COUNT, STROKE_M,
                     GripperPID, JogGrasp, JOINT_NAME)
from gripper_keys import terminal_keys
from leader_stream import reader
from preview import HERE, MAX_GAP_NS, NAMES, PreviewMap, load_profile, reversals
from table_reach import TableReachMap

ROOT = HERE.parent
MOTION = ROOT / 'scripts/motion_control.sh'
NODE = ROOT / 'Terminal_Control/install/r1_terminal_control/lib/r1_terminal_control/terminal_control_node'
URDF = ROOT / 'urdf/urdf/R1-7a-DEX1-R-2.urdf'
TARGET = '/r1_arm/leader/target'
COMMAND = '/r1_arm/command'
MAX_JOINT_SPEED_DEG_S = 35
LIVE_STATES = ('CONTROL', 'WAITING_COMMAND', 'FEEDBACK_HOLD')
LIMITS_FILE = HERE / 'config/teleop_limits.yaml'
_limits = yaml.safe_load(LIMITS_FILE.read_text())['/**']['ros__parameters']
LOWER = _limits['leader_lower_rad']
UPPER = _limits['leader_upper_rad']
LEADER_FEEDBACK_MARGIN_RAD = _limits['leader_feedback_margin_rad']


class Leader:
    def __init__(self, profile):
        self.mapping = PreviewMap(profile)
        self.follow = TableReachMap(profile)
        self.reverse = reversals()
        self.open_fraction = .5
        self.latest = None
        self.error = None

    def consume(self, source):
        try:
            for stamp, raw in source:
                pose = self.mapping.update(stamp, raw)
                if pose is None:
                    raise RuntimeError('主动臂缺轴或编码帧无效')
                if self.latest and stamp - self.latest[0] >= MAX_GAP_NS:
                    raise RuntimeError('主动臂采集间隔达到 100 ms')
                self.latest = stamp, self.follow.apply(pose).targets(
                    self.reverse, open_fraction=self.open_fraction)
        except (RuntimeError, ValueError, OSError) as exc:
            self.error = str(exc)

    def sample(self):
        if self.error:
            raise RuntimeError(self.error)
        sample = self.latest
        if sample and not 0 <= time.monotonic_ns() - sample[0] < MAX_GAP_NS:
            raise RuntimeError('主动臂完整帧已过期')
        return sample


def enter_pressed():
    if select.select([sys.stdin], [], [], 0)[0]:
        if not sys.stdin.readline():
            raise RuntimeError('控制终端已关闭')
        return True
    return False


def show_angles(target, q):
    def degrees(q):
        return ' '.join(f'{math.degrees(v):+6.1f}' for v in q)
    print(f'J1–J7（°） 主动 {degrees(target)}\n'
          f'           从动 {degrees(q)}\n'
          f'           差值 {degrees(a-b for a,b in zip(target, q))}', flush=True)


class Session:
    def __init__(self, node, leader, stopping):
        self.node, self.leader, self.stopping = node, leader, stopping
        self.fb = self.status = self.child = None
        self.status_at = 0.
        self.sent = False
        self.pub = None
        self.transition = node.create_client(Transition, '/r1_arm/transition')
        self.freeze = node.create_client(Trigger, '/r1_arm/cartesian/freeze')
        node.create_subscription(JointFeedback, '/r1_arm/feedback', self.feedback, qos_profile_sensor_data)
        node.create_subscription(String, '/r1_arm/cartesian/status', self.controller_status, 1)

    def feedback(self, msg):
        self.fb = msg
        if msg.fresh[7] and math.isfinite(msg.q[7]):
            self.leader.open_fraction = max(0., min(1., msg.q[7] / STROKE_M))

    def controller_status(self, msg):
        self.status = json.loads(msg.data)
        self.status_at = time.monotonic()

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=.003)

    def fresh_feedback(self):
        return self.fb is not None and 0 <= time.time_ns() - Time.from_msg(self.fb.stamp).nanoseconds < MAX_GAP_NS

    def driver(self):
        running = self.sent and self.fb is not None and self.fb.state in ('CONTROL', 'FEEDBACK_HOLD')
        if not self.fresh_feedback() and not (running and self.status and
                self.status['state'] == 'FEEDBACK_HOLD' and
                0 <= time.time_ns() - Time.from_msg(self.fb.stamp).nanoseconds < 200_000_000):
            raise RuntimeError('从动臂反馈过期')
        if ((not running and not all(self.fb.fresh)) or any(self.fb.error_code) or
                any(self.fb.timeout) or any(mode != 1 for mode in self.fb.mode)):
            details = []
            for i, name in enumerate((*NAMES, '夹爪')):
                if self.fb.error_code[i] or self.fb.timeout[i] or self.fb.mode[i] != 1 or not self.fb.fresh[i]:
                    details.append(f'{name} error={self.fb.error_code[i]} mode={self.fb.mode[i]} '
                                   f'timeout={self.fb.timeout[i]} fresh={self.fb.fresh[i]}')
            raise RuntimeError(f'从动臂反馈异常 {self.fb.state} {self.fb.fault_reason} ' + '，'.join(details))
        return self.fb

    def preview(self, execute):
        start = time.monotonic()
        next_print = 0.
        while not self.stopping.is_set():
            self.spin()
            sample = self.leader.sample()
            if not sample:
                if time.monotonic() - start > 5.:
                    raise RuntimeError('等待主动臂完整帧超时')
                continue
            if time.monotonic() >= next_print:
                # An idle driver exposes encoders via status, and publishes the
                # 500 Hz feedback topic only after a motion session starts.
                info = json.loads(self.call(self.transition, Transition.Request(action='status'),
                                            discovery_timeout=1. if next_print else 5.))
                if execute and (info['state'] != 'HOLD' or info['motion_active']):
                    raise RuntimeError(f'接管需要空闲 HOLD，当前为 {info["state"]}')
                motors = info['feedback']
                if len(motors) != 8 or not all(m['healthy'] for m in motors):
                    raise RuntimeError('从动臂反馈未就绪')
                # Same raw stroke and 1 µm tolerance as controllerIssue().
                stroke = motors[7]['q']
                self.leader.open_fraction = max(0., min(1., stroke / STROKE_M))
                if execute and not -1e-6 <= stroke <= STROKE_M + 1e-6:
                    raise RuntimeError(f'夹爪编码器行程 {stroke * 1000:.3f} mm 超出 0–44 mm，'
                                       '请先独立支撑、失能并将夹爪复位到行程内，再接管')
                show_angles(sample[1], [m['q'] for m in motors[:7]])
                if not next_print:
                    print('按 Enter 从实测姿态开始追随。' if execute else '只读对照，Enter 退出。', flush=True)
                next_print = time.monotonic() + 1.
            if enter_pressed():
                return execute
        return False

    def call(self, client, request, discovery_timeout=1.):
        if not client.wait_for_service(timeout_sec=discovery_timeout):
            raise RuntimeError(f'服务不可用 {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=1.)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'{client.srv_name} 未确认：' +
                               (future.result().message if future.done() else '超时'))
        return future.result().message

    def prepare_driver(self):
        deadline = time.monotonic() + 8.
        returning = False
        while time.monotonic() < deadline:
            self.spin()
            self.leader.sample()
            if self.stopping.is_set() or enter_pressed():
                raise RuntimeError('已取消接管')
            fb = self.driver()
            if fb.state == 'HOLD' and not returning:
                continue  # discard callbacks queued before motion_control.sh start
            if fb.state not in ('WAITING_COMMAND', 'RETURNING_J6'):
                raise RuntimeError(f'启动状态异常 {fb.state}')
            if not returning and fb.q[5] >= LOWER[5] - LEADER_FEEDBACK_MARGIN_RAD - 1e-12:
                return
            action = 'keep_j6_return' if returning else 'begin_j6_return'
            if not returning:
                print('J6 位于下垂区，先由驱动单轴慢速回位。', flush=True)
            result = self.call(self.transition, Transition.Request(action=action))
            if result == 'J6_READY':
                return
            if result != 'RETURNING_J6':
                raise RuntimeError(f'J6 回位未确认 {result}')
            returning = True
            time.sleep(.015)
        raise RuntimeError('从动臂未就绪')

    def stream(self, gripper, poll_keys):
        last_gripper_ns = None
        paused = False
        last_stamp = 0
        start = time.monotonic()
        while not self.stopping.is_set():
            self.spin()
            sample = self.leader.sample()
            if poll_keys():
                return
            if self.child.poll() is not None:
                raise RuntimeError('关节控制节点已退出')
            # Process launch can outlast the last pre-launch feedback sample.
            # Wait for fresh data before the first target, just as for node discovery.
            if not self.sent and time.monotonic() - start < 1. and not self.fresh_feedback():
                continue
            fb = self.driver()
            if fb.state not in LIVE_STATES:
                raise RuntimeError(f'从动臂状态 {fb.state} {fb.fault_reason}')
            state = self.status
            if not state or not state['ready'] or not self.pub.get_subscription_count():
                if self.sent or time.monotonic()-start > 5.:
                    raise RuntimeError(f'关节控制未就绪 {state and state["state"]}')
                continue
            if state['frozen'] or time.monotonic()-self.status_at > .15:
                raise RuntimeError(f'控制器已冻结或状态过期 {state["reason"]}')
            if self.node.count_publishers(COMMAND) != 1 or self.node.count_publishers(TARGET) != 1:
                raise RuntimeError('指令发布者发生变化')
            holding = (state['state'] == 'FEEDBACK_HOLD' or fb.state == 'FEEDBACK_HOLD' or
                       not all(fb.fresh) or time.time_ns() - Time.from_msg(fb.stamp).nanoseconds > 40_000_000)
            if holding and not paused:
                print('从动臂反馈延迟，暂停跟随并保持，等待反馈恢复。', flush=True)
                gripper.pause()
            elif paused and not holding:
                print(f'反馈恢复，从实测姿态重新跟随，保持 {state.get("feedback_hold_ms", 0):.1f} ms。', flush=True)
            paused = holding
            stamp, angles = sample
            if stamp == last_stamp:
                continue
            # Convert the acquisition time once per new sample. Never refresh a held frame.
            msg = JointState()
            msg.header.stamp = Time(nanoseconds=time.time_ns() - (time.monotonic_ns()-stamp)).to_msg()
            msg.name = list(NAMES)
            msg.position = [max(lo, min(hi, q)) for q, lo, hi in zip(angles, LOWER, UPPER, strict=True)]
            feedback_ns = Time.from_msg(fb.received_at[7]).nanoseconds
            # Keep the original hand timestamps flowing during feedback hold.
            # The controller needs a new hand sample, never a re-stamped cached pose.
            if not paused and (gripper.held or gripper.target is not None):
                if not 0 <= time.time_ns() - feedback_ns < MAX_GAP_NS:
                    raise RuntimeError('夹爪反馈过期')
                dt = 0. if last_gripper_ns is None else (feedback_ns - last_gripper_ns) / 1e9
                if isinstance(gripper, JogGrasp):
                    force = gripper.step_feedback(fb.q[7], fb.tau_est[7], feedback_ns / 1e9)
                else:
                    force = gripper.step(fb.q[7], fb.dq[7], dt)
                if gripper.target is not None:
                    msg.name.append(JOINT_NAME)
                    msg.position.append(gripper.target)
                    msg.effort = [0.] * 7 + [force]
            last_gripper_ns = None if paused else feedback_ns
            self.pub.publish(msg)
            if not self.sent:
                limits = state.get('leader_speed_limits_deg_s', [MAX_JOINT_SPEED_DEG_S] * 7)
                print(f'七轴跟随已开始，J1–J4 最高 {limits[0]:g}°/s，J5–J7 最高 {limits[4]:g}°/s。'
                      '当前终端 Q 闭合、W 张开，Enter 冻结。', flush=True)
            self.sent, last_stamp = True, stamp

    def run(self, driver_fd, travel_test=False):
        if not self.preview(True):
            return
        if self.node.count_publishers(COMMAND) or self.node.count_publishers(TARGET):
            raise RuntimeError('已有其他关节指令或主动臂目标发布者')
        if travel_test:
            gripper = GripperPID(travel_test=True)
            print(f'空夹行程测试：低速起动补偿 {gripper.start_assist_n:g} N，按住 Q 合、W 开。请保持指间净空。', flush=True)
        else:
            gripper = JogGrasp(lambda message: print(message, flush=True))
            print(f'夹爪行程起动力矩 {MAX_OUTPUT_NM:.3f} N·m，按住 Q 夹持 {GRIP_OUTPUT_NM:.3f} N·m。', flush=True)
        self.run_motion(driver_fd, gripper)

    def confirm_handoff(self):
        print('已冻结跟随，电机仍使能。请松开 Enter。', flush=True)
        self.wait_for_support()

    def wait_for_support(self):
        # On the rig's terminal a held Enter starts repeating after 500 ms.
        # Drain that press before offering the separate handoff confirmation.
        quiet_until = time.monotonic() + .7
        prompted = False
        while self.child.poll() is None and self.fb.state in LIVE_STATES:
            self.spin()
            now = time.monotonic()
            if enter_pressed():
                if prompted:
                    return
                quiet_until = max(quiet_until, now + .15)
            elif not prompted and now >= quiet_until:
                print('独立支撑承载后按 Enter 交接 HOLD 并结束录包。', flush=True)
                prompted = True

    def run_motion(self, driver_fd, gripper):
        self.pub = self.node.create_publisher(JointState, TARGET, qos_profile_sensor_data)
        subprocess.run([MOTION, 'start'], check=True, start_new_session=True,
                       env={**os.environ, 'R1_RECORD_LEADER': '1'})
        try:
            self.fb = None
            until = time.monotonic() + 2.
            while self.fb is None and time.monotonic() < until:
                self.spin()
            self.prepare_driver()
            if isinstance(gripper, JogGrasp):
                params = ['-p', f'leader_open_limit_n:={MAX_OUTPUT_NM / OUTPUT_NM_PER_COUNT * N_PER_COUNT}',
                          '-p', f'leader_close_limit_n:={GRIP_OUTPUT_NM / OUTPUT_NM_PER_COUNT * N_PER_COUNT}']
            else:
                params = ['-p', 'gripper_travel_test:=true']
            self.child = subprocess.Popen([
                NODE, '--ros-args', '-p', f'urdf_path:={URDF}', '-p', 'leader_follow:=true',
                '--params-file', str(LIMITS_FILE),
                *params,
                '-p', f'driver_pidfd:={driver_fd}',
                '-p', f'max_joint_speed_rad_s:={math.radians(MAX_JOINT_SPEED_DEG_S)}'],
                pass_fds=(driver_fd,), start_new_session=True)
            with terminal_keys(gripper) as poll_keys:
                self.stream(gripper, poll_keys)
        except RuntimeError as exc:
            print(f'停止跟随。{exc}', flush=True)
            raise
        finally:
            freeze_error = self.finish_motion()
        # A tracking failure remains the primary error after a successful handoff.
        if freeze_error is not None:
            raise freeze_error

    def finish_motion(self):
        freeze_error = None
        if self.sent and self.child.poll() is None and self.fb.state in LIVE_STATES:
            try:
                reply = self.call(self.freeze, Trigger.Request())
            except RuntimeError as exc:
                freeze_error = exc
                print(f'未确认控制器保持。{exc}。请先独立支撑机械臂。', flush=True)
                self.wait_for_support()
            else:
                # The controller owns the frozen command even if this terminal closes.
                if reply == 'automatic resume cancelled during feedback hold':
                    print('已取消自动恢复。电机保持状态尚未确认，请先检查独立支撑。', flush=True)
                    self.wait_for_support()
                else:
                    self.confirm_handoff()
        held = self.call(self.transition, Transition.Request(action='stop'))
        if held not in ('HOLD', 'FAULT_HOLD'):
            raise RuntimeError(f'驱动停止响应 {held}，未确认交接，请检查状态和录包')
        # The driver stops publishing feedback as soon as it takes over. End
        # the servo before bag finalization can create a spurious feedback gap.
        try:
            if self.child is not None and self.child.poll() is None:
                self.child.terminate()
                self.child.wait(timeout=3)
        finally:
            subprocess.run([MOTION, 'stop'], check=True, start_new_session=True)
        if held == 'FAULT_HOLD':
            raise RuntimeError('录包已结束，驱动仍处于 FAULT_HOLD，请检查驱动状态')
        return freeze_error


def main():
    parser = argparse.ArgumentParser(description='七轴主动臂跟随。默认只读对照，--execute 启动真机跟随。')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--gripper-travel-test', action='store_true', help='空夹行程测试，取消夹爪 ±1 N 软件限幅')
    args = parser.parse_args()
    if args.gripper_travel_test and not args.execute:
        parser.error('--gripper-travel-test 仅与 --execute 一起使用')
    profile = load_profile()
    leader = Leader(profile)
    stop = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node('r1_leader_bridge')
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stop.set())
        with ExitStack() as stack:
            if args.execute:
                # Pin the receiver to this driver instance across a terminal disconnect.
                run = ROOT / 'drivers' / os.environ.get('R1_RUN_DIR', '.run')
                pid, ticks = (run / 'driver.pid').read_text().split()
                driver_fd = os.pidfd_open(int(pid))
                stack.callback(os.close, driver_fd)
                if Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()[19] != ticks:
                    raise RuntimeError('原驱动已退出')
            _, source = stack.enter_context(reader(HERE/'build/controller_arm_monitor', profile['port'],
                                                  ','.join(map(str, profile['ids']))))
            worker = threading.Thread(target=leader.consume, args=(source,), daemon=True)
            worker.start()
            session = Session(node, leader, stop)
            if args.execute:
                session.run(driver_fd, args.gripper_travel_test)
            else:
                session.preview(False)
        node.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'跟随结束。{exc}')
