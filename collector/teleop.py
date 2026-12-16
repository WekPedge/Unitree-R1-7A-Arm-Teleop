"""Run the installed follower with the project's own leader mapping and controller."""
import argparse
from contextlib import ExitStack, contextmanager
from datetime import datetime
import json
import math
import os
from pathlib import Path
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'Controller_Arm'))
import follow
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from r1_arm_driver.srv import Transition
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from keys import terminal

DRIVER = ROOT / 'drivers/install/r1_arm_driver/lib/r1_arm_driver/arm_driver'
USB = '/dev/v4l/by-path/pci-0000:00:14.0-usbv2-0:{}:1.0-video-index0'


class SimLeader:
    """Only --sim substitutes the hand and camera hardware. The follower is real ROS."""
    open_fraction = .5

    def __init__(self):
        self.origin = time.monotonic_ns()

    def sample(self):
        n = (time.monotonic_ns() - self.origin) // 5_000_000
        t = n * .005
        return self.origin + n * 5_000_000, [
            .1 * math.sin(t), .35 + .08 * math.cos(t), 0., -.36, 0., .03, .04 * math.sin(t)]


def child_log(stack, session, name):
    return stack.enter_context((session / name).open('ab', buffering=0))


def stop_child(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


@contextmanager
def recorder(args, session, ros_args):
    local, remote = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, remote:
        config = dict(session=str(session), top=args.top, wrist=args.wrist, sim=args.sim,
                      headless=args.headless, task=args.task, ros_args=ros_args)
        proc = subprocess.Popen(
            [sys.executable, '-B', '-u', str(HERE/'recording.py'), str(remote.fileno()),
             json.dumps(config)], stdin=subprocess.DEVNULL,
            pass_fds=(remote.fileno(),), start_new_session=True)
        remote.close()
        failed = False
        try:
            # Initialisation takes place before the operator starts following.
            local.settimeout(25)
            if local.recv(100) != b'ready':
                raise RuntimeError('数采进程未能初始化')
            local.setblocking(False)

            def send(event, value=None):
                nonlocal failed
                if failed:
                    return
                try:
                    local.send(json.dumps([event, time.time_ns(), value]).encode())
                except (BrokenPipeError, ConnectionError, BlockingIOError):
                    failed = True
                    print('数采通信异常，遥操继续。请结束当前会话并检查数据。', flush=True)

            yield send
        finally:
            local.close()
            # A closed channel always seals any active recording before exit.
            code = proc.wait()
            if (code != 0 or failed) and sys.exc_info()[0] is None:
                raise RuntimeError(f'有数据未完成写入或导出，请检查 {session}')


class CollectionSession(follow.Session):
    """Reuse preview, preparation, streaming, gripper and recovery from follow.Session."""

    def __init__(self, node, leader, stopping, send, ros_args):
        super().__init__(node, leader, stopping)
        self.send = send
        self.ros_args = ros_args

    def transition_driver(self, action):
        return self.call(self.transition, Transition.Request(action=action), discovery_timeout=5.)

    def run_motion(self, driver_fd, gripper):
        # Use the same transition service as motion_control.sh. The collector's
        # episode writer owns MCAP, so there is no second whole-session bag.
        self.pub = self.node.create_publisher(JointState, follow.TARGET, qos_profile_sensor_data)
        self.transition_driver('start')
        normal = False
        try:
            self.fb = None
            # IDLE / HOLD does not publish /feedback. Match the bridge's
            # transition-start wait before entering its preparation loop.
            until = time.monotonic() + 2.
            while self.fb is None and time.monotonic() < until:
                self.spin()
            self.prepare_driver()
            cmd = [str(follow.NODE), '--ros-args', *self.ros_args,
                   '-p', f'urdf_path:={follow.URDF}', '-p', 'leader_follow:=true',
                   '--params-file', str(follow.LIMITS_FILE),
                   '-p', f'driver_pidfd:={driver_fd}',
                   '-p', f'max_joint_speed_rad_s:={math.radians(follow.MAX_JOINT_SPEED_DEG_S)}',
                   '-p', f'leader_open_limit_n:={follow.MAX_OUTPUT_NM/follow.OUTPUT_NM_PER_COUNT*follow.N_PER_COUNT}',
                   '-p', f'leader_close_limit_n:={follow.GRIP_OUTPUT_NM/follow.OUTPUT_NM_PER_COUNT*follow.N_PER_COUNT}']
            self.child = subprocess.Popen(cmd, pass_fds=(driver_fd,), start_new_session=True)
            # Allow ROS discovery / gravity registration to finish before entering
            # the bridge's live loop. No leader targets are issued during discovery.
            deadline = time.monotonic() + 6.
            while not (self.status and self.status['ready'] and self.fresh_feedback()
                       and self.pub.get_subscription_count() and self.node.count_publishers(follow.COMMAND)):
                self.spin()
                if self.child.poll() is not None or self.stopping.is_set() or time.monotonic() > deadline:
                    raise RuntimeError(f'等待跟随节点就绪失败：{self.status}')
            announced = False

            def mark(key):
                self.send('space' if key == ' ' else 'delete')

            with terminal(gripper, mark, self.send) as poll:
                def check():
                    nonlocal announced
                    if self.sent and not announced:
                        self.send('ready')
                        print('采集就绪 | 空格 开始/停止并导出 · D 删除刚停的包 · Q/W 夹爪 · Enter 结束并交接 HOLD')
                        announced = True
                    return poll()

                self.stream(gripper, check)
                normal = not self.stopping.is_set()
        finally:
            self.send('finish')
            self.handoff(normal)

    def handoff(self, normal):
        if self.sent and self.child.poll() is None and self.fb.state in follow.LIVE_STATES:
            try:
                response = self.call(self.freeze, Trigger.Request())
            except RuntimeError as exc:
                print(f'冻结未确认：{exc}')
                self.wait_for_support()
            else:
                if 'cancelled during feedback hold' in response or not normal:
                    self.wait_for_support()
        state = self.transition_driver('stop')
        if state not in ('HOLD', 'FAULT_HOLD'):
            raise RuntimeError(f'交接未确认：{state}')
        if self.child is not None:
            stop_child(self.child)
        print(f'已结束遥操，驱动状态 {state}。')
        if state == 'FAULT_HOLD':
            raise RuntimeError('请检查驱动故障信息。')


def real_fd(stack):
    run = ROOT / 'drivers' / os.environ.get('R1_RUN_DIR', '.run')
    try:
        pid, expected = (run/'driver.pid').read_text().split()
        fd = os.pidfd_open(int(pid))
        stack.callback(os.close, fd)
        ticks = Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()[19]
    except (FileNotFoundError, ProcessLookupError) as exc:
        raise RuntimeError('请先用已有 motor_enable.sh 启动从动臂驱动并进入空闲 HOLD。') from exc
    if ticks != expected:
        raise RuntimeError('原驱动进程已退出。')
    if (run/'domain').exists() and (run/'domain').read_text().strip() != os.getenv('ROS_DOMAIN_ID','0'):
        raise RuntimeError('请使用与现有驱动相同的 ROS_DOMAIN_ID。')
    return fd


def main():
    parser = argparse.ArgumentParser(description='R1-7A 双摄数采。默认使用已使能的真机，Enter 接管。')
    parser.add_argument('--sim', action='store_true', help='隔离的内存驱动、模拟主动臂和合成图像')
    parser.add_argument('--headless', action='store_true', help='只用终端，不开启双摄窗口')
    parser.add_argument('--top', default=USB.format(3))
    parser.add_argument('--wrist', default=USB.format(4))
    parser.add_argument('--task', default='Pick up the green block and place it in the blue and white box.')
    args = parser.parse_args()
    ros_args = []
    if args.sim:
        # Unique service endpoints as well as a separate local DDS domain.
        domain = str(20 + secrets.randbelow(75))
        if domain == os.getenv('ROS_DOMAIN_ID'):
            domain = '19'
        os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                          FASTRTPS_DEFAULT_PROFILES_FILE=str(HERE / 'sim_dds.xml'))
        os.environ.pop('ROS_LOCALHOST_ONLY', None)
        os.environ.pop('ROS_STATIC_PEERS', None)
        os.environ.pop('ROS_DISCOVERY_SERVER', None)
        namespace = '/collector_sim_' + secrets.token_hex(6)
        for suffix in ('transition', 'cartesian/freeze'):
            ros_args += ['-r', f'/r1_arm/{suffix}:={namespace}/{suffix}']
    elif os.path.realpath(args.top) == os.path.realpath(args.wrist):
        parser.error('顶眼和腕眼不能使用同一设备。')
    stop = threading.Event()
    rclpy.init(args=['--ros-args', *ros_args], signal_handler_options=SignalHandlerOptions.NO)
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stop.set())
        if not args.sim:
            driver_fd = real_fd(stack)
        parent = HERE / 'data' / ('sim' if args.sim else 'real')
        session = parent / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        session.mkdir(parents=True)
        print(f'会话目录 {session}')
        if args.sim:
            print('仿真模式，仅使用内存驱动与合成双摄。')
            driver = subprocess.Popen([str(DRIVER), '--ros-args', *ros_args, '-p', 'sim:=true'],
                                      stdin=subprocess.DEVNULL, stdout=child_log(stack, session, 'driver.log'),
                                      stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop_child, driver)
            driver_fd = os.pidfd_open(driver.pid)
            stack.callback(os.close, driver_fd)
            leader = SimLeader()
        else:
            print('真机模式 · 退出时 Enter 将冻结跟随并直接交接 HOLD，电机仍使能。请先支撑好机械臂。')
            profile = follow.load_profile()
            leader = follow.Leader(profile)
        send = stack.enter_context(recorder(args, session, ros_args))
        node = rclpy.create_node('r1_leader_bridge')
        stack.callback(node.destroy_node)
        bridge = CollectionSession(node, leader, stop, send, ros_args)
        if args.sim:
            bridge.transition_driver('enable')
            stack.callback(bridge.transition_driver, 'disable')
        else:
            _, source = stack.enter_context(follow.reader(
                follow.HERE/'build/controller_arm_monitor', profile['port'], ','.join(map(str, profile['ids']))))
            threading.Thread(target=leader.consume, args=(source,), daemon=True).start()
        bridge.run(driver_fd, False)
    print(f'数采已结束 · {session}')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'会话结束：{exc}')
