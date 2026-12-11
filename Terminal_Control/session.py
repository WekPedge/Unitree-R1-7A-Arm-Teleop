"""Manage the terminal controller and its two ROS-driven MuJoCo windows."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import uuid


PROJECT = Path(__file__).resolve().parent
WORKSPACE = PROJECT.parent
SCRIPTS = WORKSPACE / "scripts"
RUN = PROJECT / ".run"
STATE = RUN / "session.json"
LOG = RUN / "session.log"
NODE = PROJECT / "install/r1_terminal_control/lib/r1_terminal_control/terminal_control_node"
URDF = WORKSPACE / "urdf/urdf/R1-7a-DEX1-R-2.urdf"
VIEW_MODEL = PROJECT / ".deps/model/r1_7a_view.xml"
VIEW_PYTHON = PROJECT / ".venv/bin/python"
STATUS_TOPIC = "/r1_arm/cartesian/status"


def save_state(state):
    temp = STATE.with_suffix(".tmp")
    temp.write_text(json.dumps(state, ensure_ascii=False) + "\n", encoding="utf-8")
    temp.replace(STATE)


def read_state():
    try:
        return json.loads(STATE.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {"state": "STOPPED"}


def process_ticks(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(") ", 1)[1].split()
        return fields[19] if fields[0] not in {"Z", "X"} else None
    except (FileNotFoundError, ProcessLookupError, IndexError):
        return None


def session_pidfd(state):
    pid = state.get("pid")
    ticks = state.get("process_start")
    if not pid or not ticks or process_ticks(pid) != ticks:
        return None
    try:
        fd = os.pidfd_open(pid)
    except ProcessLookupError:
        return None
    if process_ticks(pid) == ticks:
        return fd
    os.close(fd)
    return None


def check_prerequisites():
    if not all(path.is_file() for path in (NODE, URDF, VIEW_MODEL, VIEW_PYTHON)):
        raise RuntimeError("末端控制构建产物不全。先执行 ./scripts/build_terminal_control.sh。")
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("未找到图形桌面会话，无法开启两个 MuJoCo 窗口。")
    result = subprocess.run(
        [sys.executable, str(SCRIPTS / "driver_shell_client.py"), "transition", "status"],
        timeout=17, capture_output=True, text=True, check=False,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "无法查询 ROS 2 电机驱动。")
    report = json.loads(result.stdout)
    if not report.get("motion_active"):
        raise RuntimeError("运动会话尚未启动。先执行 ./scripts/motion_control.sh start。")
    if report.get("state") not in {"WAITING_COMMAND", "CONTROL"}:
        raise RuntimeError(
            f"运动会话状态为 {report.get('state')}。请先检查 ./scripts/motion_control.sh status。"
        )
    motors = report.get("feedback", [])
    if len(motors) != 8 or not all(motor.get("healthy") for motor in motors):
        raise RuntimeError("电机反馈未就绪，请先查看 ./scripts/motion_control.sh status。")


def stop_motion(ros_node, controller):
    import rclpy
    from std_srvs.srv import Trigger

    if controller.poll() is None:
        client = ros_node.create_client(Trigger, "/r1_arm/cartesian/freeze")
        try:
            if client.wait_for_service(timeout_sec=1.0):
                response = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(ros_node, response, timeout_sec=1.0)
                if response.done() and response.result() is not None:
                    print("Freeze:", response.result().message, flush=True)
                else:
                    print("Freeze service did not acknowledge; stopping the motion session.", flush=True)
        except (RuntimeError, OSError) as error:
            print(f"Freeze call failed: {error}", flush=True)
        finally:
            ros_node.destroy_client(client)

    try:
        result = subprocess.run(
            [str(SCRIPTS / "motion_control.sh"), "stop"],
            timeout=28, check=False, capture_output=True, text=True,
        )
        detail = "\n".join(text.strip() for text in (result.stdout, result.stderr) if text.strip())
        print(detail, flush=True)
        return result.returncode == 0, detail
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, f"运动会话停止未确认：{error}"


def terminate_children(children):
    for child in children:
        if child is not None and child.poll() is None:
            child.terminate()
    for child in children:
        if child is None:
            continue
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


def supervise(token, tcp_xyz, tcp_rpy):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    stopping = False

    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    state = {"token": token, "pid": os.getpid(), "process_start": process_ticks(os.getpid()),
             "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"), "state": "STARTING",
             "log": str(LOG)}
    save_state(state)
    view = controller = ros_node = None
    engaged = False
    controller_status = {}
    views_ready = RUN / f"views-{token}.ready"
    started = time.monotonic()

    def remember_status(message):
        nonlocal controller_status, engaged
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict):
                return
            controller_status = status
            if status.get("ready") is True:
                engaged = True
        except (TypeError, ValueError):
            pass

    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        ros_node = rclpy.create_node("r1_terminal_control_supervisor")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        ros_node.create_subscription(String, STATUS_TOPIC, remember_status, qos)
        # Allow DDS discovery before deciding whether another command publisher owns the input.
        discovery_until = time.monotonic() + 0.35
        while not stopping and time.monotonic() < discovery_until:
            rclpy.spin_once(ros_node, timeout_sec=0.04)
        if stopping:
            return
        if ros_node.count_publishers("/r1_arm/command") or ros_node.count_publishers(STATUS_TOPIC):
            raise RuntimeError("已有节点在发布关节指令或末端控制状态，请先停止该节点。")

        view = subprocess.Popen(
            [str(VIEW_PYTHON), str(PROJECT / "mujoco_views.py"), "--model", str(VIEW_MODEL),
             "--ready-file", str(views_ready)],
            cwd=PROJECT, stdin=subprocess.DEVNULL,
        )
        while not stopping and not views_ready.is_file():
            if view.poll() is not None:
                raise RuntimeError(f"MuJoCo 窗口启动失败（退出码 {view.returncode}）。")
            if time.monotonic() - started > 12:
                raise RuntimeError("等待两个 MuJoCo 窗口就绪超时。")
            time.sleep(0.05)
        if stopping:
            return

        controller = subprocess.Popen(
            [str(NODE), "--ros-args", "-p", f"urdf_path:={URDF}",
             "-p", f"tcp_xyz:={json.dumps(tcp_xyz)}", "-p", f"tcp_rpy:={json.dumps(tcp_rpy)}"],
            cwd=PROJECT, stdin=subprocess.DEVNULL,
        )
        ready_deadline = time.monotonic() + 8
        next_status = 0.0
        while not stopping:
            if view.poll() is not None:
                if view.returncode != 0 or not engaged:
                    raise RuntimeError(f"MuJoCo 退出（退出码 {view.returncode}）。")
                break
            if controller.poll() is not None:
                raise RuntimeError(f"末端控制节点退出（退出码 {controller.returncode}）。")
            rclpy.spin_once(ros_node, timeout_sec=0.05)
            now = time.monotonic()
            if engaged:
                state["state"] = "RUNNING"
            elif now > ready_deadline:
                raise RuntimeError(f"末端控制未就绪：{controller_status or '没有收到节点状态'}")
            if now >= next_status:
                state["controller"] = controller_status
                save_state(state)
                next_status = now + 0.25
    except (OSError, RuntimeError, ValueError) as error:
        state["error"] = str(error)
        print(state["error"], file=sys.stderr, flush=True)
    finally:
        state["state"] = "STOPPING"
        save_state(state)
        try:
            if engaged and controller is not None:
                stopped, detail = stop_motion(ros_node, controller)
                state["motion_stop"] = detail
                if not stopped:
                    state.setdefault("error", "运动停止未确认，请检查驱动状态。")
        finally:
            terminate_children((controller, view))
            views_ready.unlink(missing_ok=True)
            if ros_node is not None:
                ros_node.destroy_node()
            rclpy.try_shutdown()
            state["state"] = "FAILED" if state.get("error") else "STOPPED"
            save_state(state)


def start(args):
    previous = session_pidfd(read_state())
    if previous is not None:
        os.close(previous)
        raise RuntimeError("末端控制已启动，请使用 status 或 stop。")
    check_prerequisites()
    token = uuid.uuid4().hex
    env = os.environ.copy()
    env["ROS_LOG_DIR"] = str(RUN / "ros_logs")
    with LOG.open("wb") as log:
        worker = subprocess.Popen(
            [sys.executable, __file__, "_supervise", token, json.dumps(args.tcp_xyz),
             json.dumps(args.tcp_rpy)],
            start_new_session=True, stdin=subprocess.DEVNULL, stdout=log, stderr=log, env=env,
        )
    try:
        deadline = time.monotonic() + 23
        while time.monotonic() < deadline:
            state = read_state()
            if worker.poll() is not None or (state.get("token") == token and state["state"] == "FAILED"):
                raise RuntimeError(f"启动失败：{state.get('error', '进程已退出')}。日志：{LOG}")
            if state.get("token") == token and state["state"] == "RUNNING":
                print(f"末端控制和两个 MuJoCo 窗口已就绪。日志：{LOG}")
                return
            time.sleep(0.05)
    except KeyboardInterrupt:
        worker.terminate()
        raise
    worker.terminate()
    raise RuntimeError(f"启动超时，已请求退出。日志：{LOG}")


def status():
    state = read_state()
    fd = session_pidfd(state)
    if fd is not None:
        os.close(fd)
    elif state["state"] in {"STARTING", "RUNNING", "STOPPING"}:
        state["state"] = "FAILED"
        state["error"] = "末端控制进程已退出，请检查日志和驱动状态。"
    print(json.dumps(state, ensure_ascii=False))


def stop():
    state = read_state()
    fd = session_pidfd(state)
    if fd is None:
        print("末端控制当前未运行。")
        return
    try:
        signal.pidfd_send_signal(fd, signal.SIGTERM)
        if not select.select([fd], [], [], 38)[0]:
            raise RuntimeError(f"停止未确认，请查看 {LOG}。")
    finally:
        os.close(fd)
    state = read_state()
    if state.get("state") == "FAILED":
        raise RuntimeError(f"{state.get('error', '停止未确认')} 日志：{LOG}")
    print(state.get("motion_stop") or "末端控制已停止。")


def main(argv):
    if argv and argv[0] == "_supervise":
        supervise(argv[1], json.loads(argv[2]), json.loads(argv[3]))
        return 0
    parser = argparse.ArgumentParser(prog="terminal_control.sh", description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    begin = commands.add_parser("start")
    begin.add_argument("--tcp-xyz", type=float, nargs=3, default=[0.0] * 3, metavar=("X", "Y", "Z"))
    begin.add_argument("--tcp-rpy", type=float, nargs=3, default=[0.0] * 3, metavar=("R", "P", "Y"))
    commands.add_parser("status")
    commands.add_parser("stop")
    args = parser.parse_args(argv)
    if args.action == "start" and not all(math.isfinite(v) for v in args.tcp_xyz + args.tcp_rpy):
        parser.error("TCP 参数必须是有限数值")
    os.umask(0o077)
    if args.action == "status":
        status()
        return 0
    RUN.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (RUN / "management.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.action == "start":
            start(args)
        else:
            stop()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
        print(error, file=sys.stderr)
        sys.exit(1)
