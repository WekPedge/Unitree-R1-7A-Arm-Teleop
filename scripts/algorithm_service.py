"""Start and stop an official R1-7A algorithm using a persistent local session."""

import argparse
import errno
import fcntl
import json
import os
from pathlib import Path
import pty
import select
import signal
import stat
import subprocess
import sys
import time
from datetime import datetime


WORKSPACE = Path(__file__).resolve().parents[1]
ALGO = WORKSPACE / "algo"
TOOLS = ("gravity_compensation", "roboplan_record")
MODELS = {
    "left": "R1_Robotic_Arm_L_V1.2-1127/R1_Robotic_Arm_L_V1.2-1127/urdf/"
            "R1_Robotic_Arm_L_V1.2-1127.urdf",
    "right": "R1_Robotic_Arm_R_V1.2-1023/R1_Robotic_Arm_V1.2/R1_Robotic_Arm/urdf/"
             "R1_Robotic_Arm.urdf",
}
READY = {
    "gravity_compensation": b"Entering zero-gravity loop.",
    "roboplan_record": b"Sending one stop frame before zero-gravity mode.",
}
ACTIVE = {"starting", "running", "stopping"}
STOP_COMMANDS = {
    "driver": "./scripts/motor_enable.sh stop",
    "gravity_compensation": "./scripts/gravity_compensation.sh stop",
    "roboplan_record": "./scripts/roboplan_record.sh stop",
    "console": "stop the web console with Ctrl+C",
}


class Session:
    def __init__(self, name, directory=None):
        self.name = name
        directory = directory if directory is not None else WORKSPACE / ".run/algo"
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.log_path = directory / f"{name}.log"
        self.state_path = directory / f"{name}.json"
        self.manage_path = directory / f"{name}.manage.lock"
        self.input_path = directory / f"{name}.stdin"
        self.attach_path = directory / f"{name}.attach.lock"
        self.recording = name == "roboplan_record"

    def save(self, state):
        temp = self.state_path.with_suffix(".tmp")
        temp.write_text(json.dumps(state), encoding="utf-8")
        temp.replace(self.state_path)

    def load(self):
        try:
            return json.loads(self.state_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}


def process_start(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(") ", 1)[1].split()
        return fields[19] if fields[0] not in {"Z", "X"} else None
    except (FileNotFoundError, ProcessLookupError, IndexError):
        return None


def process_matches(pid, start):
    return pid and start and process_start(pid) == start


def pidfd_for(state):
    pid = state.get("pid")
    if not process_matches(pid, state.get("process_start")):
        return None
    try:
        fd = os.pidfd_open(pid)
    except ProcessLookupError:
        return None
    if not process_matches(pid, state.get("process_start")):
        os.close(fd)
        return None
    return fd


def stop_child(child, stdin_keeper, *, send_signal=False):
    if child.poll() is not None:
        return
    if stdin_keeper is not None:
        try:
            os.write(stdin_keeper, b"q\n")
        except BlockingIOError:
            pass
    if stdin_keeper is None or send_signal:
        child.terminate()


def read_output(leader):
    try:
        return os.read(leader, 16384)
    except OSError as error:
        if error.errno != errno.EIO:
            raise
        return b""


def supervise(session, command, owner_fd):
    """Own the process, lock, stdin keeper and logs until the SDK child exits."""
    signal_pending = False

    def on_stop(_signum, _frame):
        nonlocal signal_pending
        signal_pending = True

    signal.signal(signal.SIGTERM, on_stop)
    signal.signal(signal.SIGINT, on_stop)
    state = {
        "pid": os.getpid(),
        "process_start": process_start(os.getpid()),
        "state": "starting",
        "ready": False,
        "clean_stop": False,
    }
    session.save(state)
    started = time.monotonic()
    stdin_keeper = None
    child_stdin = subprocess.DEVNULL
    leader = follower = None
    child = None
    try:
        if session.recording:
            session.input_path.unlink(missing_ok=True)
            os.mkfifo(session.input_path, 0o600)
            stdin_keeper = os.open(session.input_path, os.O_RDWR | os.O_NONBLOCK)
            child_stdin = os.open(session.input_path, os.O_RDONLY)
        leader, follower = pty.openpty()
        child = subprocess.Popen(
            command, cwd=ALGO / "bin", stdin=child_stdin, stdout=follower, stderr=follower,
            pass_fds=(owner_fd,), start_new_session=True,
        )
        os.close(follower)
        follower = None
        if child_stdin != subprocess.DEVNULL:
            os.close(child_stdin)
            child_stdin = subprocess.DEVNULL

        stop_at = None
        next_stop = None
        tail = b""
        pt_closed = False
        with session.log_path.open("ab", buffering=0) as log:
            while not pt_closed or child.poll() is None:
                now = time.monotonic()
                if child.poll() is None:
                    if not state["ready"] and stop_at is None and now - started >= 8:
                        signal_pending = True
                        state["error"] = "SDK did not report readiness before timeout"
                    if signal_pending:
                        signal_pending = False
                        if stop_at is None:
                            stop_at = now
                            state["state"] = "stopping"
                            session.save(state)
                        next_stop = now
                    if next_stop is not None and now >= next_stop:
                        stop_child(child, stdin_keeper, send_signal=now - stop_at >= 2)
                        next_stop = now + 0.5
                if pt_closed:
                    time.sleep(0.05)
                    continue
                if not select.select([leader], [], [], 0.05)[0]:
                    continue
                chunk = read_output(leader)
                if not chunk:
                    pt_closed = True
                    continue
                log.write(chunk)
                tail = (tail + chunk)[-65536:]
                if (not state["ready"] and stop_at is None and child.poll() is None and
                        b"Feedback ready for all 7 joints." in tail and READY[session.name] in tail):
                    state.update(state="running", ready=True)
                    session.save(state)
                if b"\nDone.\r\n" in tail or b"\nDone.\n" in tail:
                    state["clean_stop"] = True
        code = child.wait()
        state["exit_code"] = code
        state["state"] = "stopped" if code == 0 and state["clean_stop"] else "failed"
        if not state["ready"]:
            state.setdefault("error", "SDK exited before readiness")
        elif not state["clean_stop"]:
            state.setdefault("error", "SDK did not report completing its stop sequence")
    except OSError as error:
        state.update(state="failed", error=str(error))
        # Drain the PTY during graceful stop even if the log could not be
        # written. If the SDK doesn't exit, it still has its own lock FD.
        started_stop = next_stop = time.monotonic()
        while child is not None and child.poll() is None:
            now = time.monotonic()
            if now - started_stop >= 7:
                state["error"] += f"; SDK PID {child.pid} may still own the serial lock"
                break
            if now >= next_stop:
                stop_child(child, stdin_keeper, send_signal=now - started_stop >= 2)
                next_stop = now + 0.5
            try:
                if select.select([leader], [], [], 0.05)[0] and read_output(leader):
                    continue
            except OSError:
                pass
            time.sleep(0.05)
    finally:
        for fd in (leader, follower, stdin_keeper, child_stdin):
            if fd is not None and fd != subprocess.DEVNULL:
                os.close(fd)
        session.input_path.unlink(missing_ok=True)
        try:
            session.save(state)
        finally:
            os.close(owner_fd)


def held_by_driver():
    # Cover a pre-migration process or a direct launch outside the shared lock.
    driver_dir = WORKSPACE / "drivers"
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            target = Path(os.readlink(entry / "exe").removesuffix(" (deleted)"))
        except OSError:
            continue
        if target.name == "arm_driver" and target.is_relative_to(driver_dir):
            return True
    return False


def acquire_ownership(name):
    lock_path = Path(os.environ.get("R1_HARDWARE_LOCK", WORKSPACE / ".run/hardware.lock"))
    if not lock_path.is_absolute():
        raise ValueError("R1_HARDWARE_LOCK must be an absolute path.")
    lock_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    lock = lock_path.open("a+", encoding="utf-8")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.seek(0)
        owner = lock.readline().strip()
        lock.close()
        command = STOP_COMMANDS.get(owner)
        if command:
            raise ValueError(f"Control is already owned by {owner}. First run: {command}") from None
        raise ValueError("Another controller owns the arm. Stop it before starting this service.") from None
    if held_by_driver():
        lock.close()
        raise ValueError("Traditional driver is active. First run: ./scripts/motor_enable.sh stop")
    lock.seek(0)
    lock.truncate()
    lock.write(name + "\n")
    lock.flush()
    return lock


def algorithm_command(session, args):
    binary = ALGO / "bin" / session.name
    if not os.access(binary, os.X_OK):
        raise ValueError(f"Missing executable: {binary}. Build algo first.")
    port = Path(args.tty).resolve(strict=True)
    if not port.is_relative_to("/dev") or not stat.S_ISCHR(port.stat().st_mode):
        raise ValueError(f"Expected a serial device under /dev: {port}")
    if not os.access(port, os.R_OK | os.W_OK):
        raise ValueError(f"Serial device is not readable and writable: {port}")
    if subprocess.run(["fuser", "--", str(port)], capture_output=True, check=False).returncode == 0:
        raise ValueError(f"Serial device is occupied: {port}. Stop its existing controller first.")

    model = args.urdf.resolve() if args.urdf else ALGO / "urdf" / MODELS[args.hand]
    if not model.is_file():
        raise ValueError(f"Missing URDF: {model}. Extract algo/urdf/URDF_R1-7A.tar.gz first.")
    command = [
        str(binary), "-l" if args.hand == "left" else "-r", "--port", str(port),
        "--urdf", str(model),
    ]
    if session.recording:
        output = (args.output.resolve() if args.output else
                  session.log_path.parent / "trajectories" /
                  f"recorded_{datetime.now():%Y%m%d_%H%M%S_%f}.csv")
        output.parent.mkdir(parents=True, exist_ok=True)
        command += ["-o", str(output)]
    return command


def start_service(session, args):
    with acquire_ownership(session.name) as lock:
        command = algorithm_command(session, args)
        session.state_path.unlink(missing_ok=True)
        with session.log_path.open("wb") as log:
            worker = subprocess.Popen(
                [sys.executable, __file__, session.name, "_supervise", str(lock.fileno()), *command],
                pass_fds=(lock.fileno(),), stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                start_new_session=True,
            )
        try:
            deadline = time.monotonic() + 13
            while time.monotonic() < deadline:
                state = session.load()
                if worker.poll() is not None:
                    detail = state.get("error", f"supervisor exited with code {worker.returncode}")
                    raise ValueError(f"Start failed: {detail}. See {session.log_path}")
                if state.get("state") == "running":
                    print(f"{session.name} running. Log: {session.log_path}")
                    if session.recording:
                        print(f"Trajectory CSV: {command[-1]}")
                        print("Use ./scripts/roboplan_record.sh attach to teach and replay.")
                    return
                time.sleep(0.05)
        except KeyboardInterrupt:
            worker.terminate()
            raise
        worker.terminate()
        raise ValueError(f"Start was not confirmed; stop requested. See {session.log_path}")


def stop_service(session):
    state = session.load()
    fd = pidfd_for(state)
    if fd is not None:
        try:
            signal.pidfd_send_signal(fd, signal.SIGTERM)
            if not select.select([fd], [], [], 8)[0]:
                raise ValueError(f"Stop not yet confirmed; the service still owns its lock. See {session.log_path}")
        finally:
            os.close(fd)
        state = session.load()
    if state and not state.get("clean_stop"):
        raise ValueError(f"SDK stop sequence was not confirmed. See {session.log_path}")
    print(f"{session.name} stopped.")


def status_service(session):
    state = session.load()
    if state.get("state") in ACTIVE and not process_matches(state.get("pid"), state.get("process_start")):
        state = {**state, "state": "failed", "error": "supervisor is no longer running"}
    print(json.dumps({**(state or {"state": "stopped"}), "log": str(session.log_path)}))


def attach(session):
    if not sys.stdin.isatty():
        raise ValueError("attach requires an interactive terminal.")
    with session.attach_path.open("a") as attach_lock:
        try:
            fcntl.flock(attach_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError("A terminal is already attached.") from None
        state = session.load()
        fd = pidfd_for(state)
        if fd is None or state.get("state") != "running":
            if fd is not None:
                os.close(fd)
            raise ValueError("No running teach-and-replay session. Use start first.")
        try:
            with session.log_path.open("rb") as log:
                log.seek(max(0, log.seek(0, os.SEEK_END) - 8192))
                fifo = os.open(session.input_path, os.O_WRONLY | os.O_NONBLOCK)
                try:
                    print("Enter advances, q + Enter stops, Ctrl-D detaches.", flush=True)
                    pending = b""
                    while True:
                        output = log.read(16384)
                        if output:
                            sys.stdout.buffer.write(output)
                            sys.stdout.flush()
                        readable, _, _ = select.select([sys.stdin.fileno(), fd], [], [], 0.1)
                        if fd in readable:
                            sys.stdout.buffer.write(log.read())
                            sys.stdout.flush()
                            return
                        if sys.stdin.fileno() not in readable:
                            continue
                        data = os.read(sys.stdin.fileno(), 4096)
                        if not data:
                            return
                        *lines, pending = (pending + data).split(b"\n")
                        for line in lines:
                            if line.strip() in {b"q", b"Q"}:
                                os.write(fifo, b"q\n")
                            elif not line.strip():
                                os.write(fifo, b"\n")
                            else:
                                print("Use Enter to advance, q + Enter to stop, or Ctrl-D to detach.")
                finally:
                    os.close(fifo)
        finally:
            os.close(fd)


def public_args(name, argv):
    parser = argparse.ArgumentParser(prog=f"{name}.sh")
    actions = parser.add_subparsers(dest="action", required=True)
    start = actions.add_parser("start", help="start on a supported seven-axis arm")
    start.add_argument("--seven-axis", action="store_true", required=True,
                       help="acknowledge the target is supported by the seven-axis SDK")
    start.add_argument("--tty", required=True, help="serial device path")
    hand = start.add_mutually_exclusive_group(required=True)
    hand.add_argument("-r", "--right", action="store_const", const="right", dest="hand")
    hand.add_argument("-l", "--left", action="store_const", const="left", dest="hand")
    start.add_argument("--urdf", type=Path)
    actions.add_parser("status")
    actions.add_parser("stop")
    if name == "roboplan_record":
        start.add_argument("-o", "--output", type=Path, help="trajectory CSV path")
        actions.add_parser("attach")
    return parser.parse_args(argv)


def main():
    name, *argv = sys.argv[1:]
    if name not in TOOLS:
        return 2
    try:
        if argv and argv[0] == "_supervise":
            supervise(Session(name), argv[2:], int(argv[1]))
            return 0
        args = public_args(name, argv)
        os.umask(0o077)
        session = Session(name)
        if args.action == "attach":
            attach(session)
        elif args.action == "status":
            status_service(session)
        else:
            with session.manage_path.open("a") as management:
                fcntl.flock(management, fcntl.LOCK_EX)
                if args.action == "start":
                    start_service(session, args)
                else:
                    stop_service(session)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
