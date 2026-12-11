"""Offline checks for the algorithm supervisor with fake SDK children."""

import fcntl
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time
import unittest


SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import algorithm_service as service


TEACH_CHILD = """
import sys
print("Feedback ready for all 7 joints.")
print("Sending one stop frame before zero-gravity mode.")
for line in sys.stdin:
    if line.strip() == "q":
        print("Sending stop (mode 0).")
        print("Done.")
        break
    print("advance received")
"""
GRAVITY_CHILD = """
import signal
import time
active = True
def stop(signum, frame):
    global active
    active = False
signal.signal(signal.SIGTERM, stop)
print("Feedback ready for all 7 joints.")
print("Entering zero-gravity loop.")
while active:
    time.sleep(0.01)
print("Sending stop (mode 0).")
print("Done.")
"""


def until(predicate, delay=5):
    end = time.monotonic() + delay
    while time.monotonic() < end:
        result = predicate()
        if result:
            return result
        time.sleep(0.02)
    raise AssertionError("condition did not become true")


class AlgorithmServiceTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.lock = self.directory / "hardware.lock"

    def spawn_supervisor(self, name, source, *, held=True):
        session = service.Session(name, self.directory)
        script = """
import os
from pathlib import Path
import sys
sys.path.insert(0, sys.argv[1])
import algorithm_service as service
service.ALGO = Path(sys.argv[2])
service.supervise(service.Session(sys.argv[3], service.ALGO), [sys.executable, "-c", sys.argv[5]], int(sys.argv[4]))
"""
        (self.directory / "bin").mkdir(exist_ok=True)
        with self.lock.open("a") as lock:
            if held:
                fcntl.flock(lock, fcntl.LOCK_EX)
            worker = subprocess.Popen(
                [sys.executable, "-c", script, str(SCRIPTS), str(self.directory), name,
                 str(lock.fileno()), source],
                pass_fds=(lock.fileno(),),
            )
        self.addCleanup(self.shutdown_test_process, worker, session)
        return worker, session

    @staticmethod
    def shutdown_test_process(worker, session):
        if worker.poll() is None:
            worker.terminate()
            try:
                worker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                if session.input_path.exists():
                    fd = os.open(session.input_path, os.O_WRONLY | os.O_NONBLOCK)
                    os.write(fd, b"q\n")
                    os.close(fd)
                worker.wait(timeout=5)

    def assert_lock_held(self):
        with self.lock.open("a") as lock:
            with self.assertRaises(BlockingIOError):
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_gravity_start_and_stop(self):
        worker, session = self.spawn_supervisor("gravity_compensation", GRAVITY_CHILD)
        until(lambda: session.load().get("state") == "running")
        self.assert_lock_held()
        service.stop_service(session)
        worker.wait(5)
        self.assertEqual(session.load()["state"], "stopped")

    def test_teach_input_persists_across_terminal_detach(self):
        worker, session = self.spawn_supervisor("roboplan_record", TEACH_CHILD)
        until(lambda: session.load().get("state") == "running")
        self.assert_lock_held()
        for _ in range(2):
            script = """
from pathlib import Path
import sys
sys.path.insert(0, sys.argv[1])
import algorithm_service as service
service.attach(service.Session("roboplan_record", Path(sys.argv[2])))
"""
            leader, follower = pty.openpty()
            client = subprocess.Popen(
                [sys.executable, "-c", script, str(SCRIPTS), str(self.directory)],
                stdin=follower, stdout=follower, stderr=follower,
            )
            os.close(follower)
            try:
                self.assertTrue(select.select([leader], [], [], 3)[0], "terminal did not attach")
                self.assertIn(b"Ctrl-D detaches", os.read(leader, 4096))
                os.write(leader, b"\n")
                os.write(leader, b"\x04")
                self.assertEqual(client.wait(4), 0)
            finally:
                os.close(leader)
                if client.poll() is None:
                    client.terminate()
                    client.wait(timeout=3)
        until(lambda: session.log_path.read_text().count("advance received") == 2)
        self.assertIsNone(worker.poll(), "detaching should leave the SDK child running")
        service.stop_service(session)
        worker.wait(5)
        self.assertEqual(session.load()["state"], "stopped")

    def test_startup_requires_sdk_ready(self):
        worker, session = self.spawn_supervisor(
            "gravity_compensation", 'print("no motor feedback"); raise SystemExit(1)'
        )
        worker.wait(5)
        state = session.load()
        self.assertEqual(state["state"], "failed")
        self.assertFalse(state["ready"])

    def test_driver_lock_refuses_algorithm_before_opening_device(self):
        with self.lock.open("a+") as lock:
            lock.write("driver\n")
            lock.flush()
            fcntl.flock(lock, fcntl.LOCK_EX)
            for name in service.TOOLS:
                proc = subprocess.run(
                    [str(SCRIPTS / f"{name}.sh"), "start", "--seven-axis", "-r",
                     "--tty", "/dev/nonexistent-r1-test"],
                    env={**os.environ, "R1_HARDWARE_LOCK": str(self.lock)},
                    capture_output=True, text=True, timeout=5,
                )
                self.assertEqual(proc.returncode, 1)
                self.assertIn("./scripts/motor_enable.sh stop", proc.stderr)


if __name__ == "__main__":
    unittest.main()
