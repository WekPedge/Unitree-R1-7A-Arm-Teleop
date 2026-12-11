#!/usr/bin/env python3
"""Exercise the arm driver's simulation, scripts, ROS topics and recorded bags.

Run after sourcing ROS 2 Jazzy and drivers/install/setup.bash.
All logs, run state, and bags are retained under drivers/.acceptance/.
"""

import fcntl
import json
import os
import re
import secrets
import subprocess
import tempfile
import threading
import time
from collections import Counter, deque
from pathlib import Path


DRIVERS = Path(__file__).resolve().parents[1]
SCRIPTS = DRIVERS.parent / "scripts"
COMMAND = "/r1_arm/command"
APPLIED = "/r1_arm/applied_command"
FEEDBACK = "/r1_arm/feedback"
TRANSITION = "/r1_arm/transition"
JOINTS = 8


def check(condition, detail):
    if not condition:
        raise AssertionError(detail)


def nsec(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def wait_for(predicate, description, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        result = predicate()
        if result:
            return result
        time.sleep(0.01)
    raise AssertionError(f"Timed out: {description}")


def script(name, *args, expected_exit=0):
    result = subprocess.run(
        [str(SCRIPTS / f"{name}.sh"), *args],
        cwd=DRIVERS, check=False, capture_output=True, text=True, timeout=45,
    )
    check(result.returncode == expected_exit,
          f"{name} {' '.join(args)} exited {result.returncode}:\n"
          f"{result.stdout}{result.stderr}")
    return (result.stdout if expected_exit == 0 else result.stderr).strip()


def verify_session_lock(held):
    with open(os.environ["R1_HARDWARE_LOCK"], "r+", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            check(held and lock.read().strip() == "driver", "Unexpected lock owner")
        else:
            check(not held, "Driver released the lock while still running")
            lock.write("gravity_compensation\n")
            lock.truncate()
            lock.flush()
            detail = script("motor_enable", "start", "--sim", expected_exit=1)
            check("gravity_compensation.sh stop" in detail, detail)


def status(state, *, active):
    report = json.loads(script("motion_control", "status"))
    check(report["state"] == state and report["motion_active"] is active, report)
    check(report["target_rate_hz"] == 500, report)
    check(len(report["feedback"]) == JOINTS, report)
    for row in report["feedback"]:
        check({"q", "dq", "tau_est", "mode", "timeout", "error_code", "fresh",
               "healthy", "age_ms"} <= row.keys(), row)
    return report


def assert_pose(actual, expected, detail):
    tolerance = [0.01] * 7 + [0.001]
    check(all(abs(val - target) < limit
              for val, target, limit in zip(actual, expected, tolerance, strict=True)),
          f"{detail}: {list(actual)} vs {list(expected)}")


def assert_command_holds(command, expected, detail):
    check(command is not None, f"{detail}: no applied command")
    assert_pose(command.q, expected, detail)
    check(all(value == 0 for value in command.dq), f"{detail}: dq={list(command.dq)}")
    check(all(value == 0 for value in command.tau), f"{detail}: tau={list(command.tau)}")


def verify_bag(start_output, expected_states, bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from r1_arm_driver.msg import JointFeedback

    match = re.search(r"(?m)^rosbag:\s*(.+)$", start_output)
    check(match is not None, f"Could not find rosbag path in output: {start_output}")
    bag = Path(match.group(1)).resolve()
    check(bag.is_relative_to(bag_dir), bag)
    check((bag / "metadata.yaml").is_file(), f"Bag metadata missing: {bag}")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
    counts = Counter()
    states = set()
    while reader.has_next():
        topic, data, _ = reader.read_next()
        counts[topic] += 1
        if topic == FEEDBACK:
            states.add(deserialize_message(data, JointFeedback).state)
    check(all(counts[topic] for topic in (COMMAND, APPLIED, FEEDBACK)), counts)
    check(expected_states <= states, f"Recorded states: {states} in {bag}")
    print(f"Verified bag {bag.name}: {dict(counts)}", flush=True)


class RosProbe:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from r1_arm_driver.msg import JointCommand, JointFeedback
        from r1_arm_driver.srv import Transition

        self.loaded = False
        self.gravity_j2 = None
        self.command_type = JointCommand
        self.service_type = Transition
        self.feedback = deque(maxlen=4096)
        self.applied = deque(maxlen=4096)
        self.goal = None
        self.node = rclpy.create_node("r1_acceptance_sim")
        self.publisher = self.node.create_publisher(JointCommand, COMMAND, 10)
        self.node.create_subscription(JointFeedback, FEEDBACK, lambda msg: self.feedback.append(msg), 100)
        self.node.create_subscription(JointCommand, APPLIED, lambda msg: self.applied.append(msg), 100)
        self.client = self.node.create_client(Transition, TRANSITION)
        self.node.create_timer(0.005, self.publish)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def publish(self):
        goal = self.goal
        if goal is None:
            return
        command = self.command_type()
        command.stamp = self.node.get_clock().now().to_msg()
        command.q = goal
        command.dq = [0.03] + [0.0] * 7
        command.tau = [0.2] + [0.0] * 7
        command.kp = [12.0] * 7 + [3.0]
        command.kd = [0.5] * 7 + [0.05]
        if self.loaded:
            command.kp[3], command.kd[3], command.tau[3] = 60., 1., -1.5
        if self.gravity_j2 is not None:
            command.kp = [60.] * 7 + [3.]
            command.dq[0] = command.tau[0] = 0.
            command.tau[1] = self.gravity_j2
        self.publisher.publish(command)

    def transition(self, action):
        check(self.client.wait_for_service(timeout_sec=5), "Driver service unavailable")
        request = self.service_type.Request()
        request.action = action
        future = self.client.call_async(request)
        wait_for(future.done, f"response to {action}")
        response = future.result()
        check(response.success, response.message)
        return response.message

    def wait_state(self, name):
        def matching():
            last = self.feedback[-1] if self.feedback else None
            return last if last and last.state == name else None
        return wait_for(matching, f"feedback state {name}")

    def latest_applied(self):
        return self.applied[-1] if self.applied else None

    def check_rates(self):
        window_start = self.node.get_clock().now().nanoseconds
        time.sleep(1.25)
        for stream_name, messages in ((FEEDBACK, self.feedback), (APPLIED, self.applied)):
            samples = [sample for sample in list(messages)
                       if nsec(sample.stamp) >= window_start]
            stamps = [nsec(sample.stamp) for sample in samples]
            check(len(stamps) >= 500 and stamps[-1] - stamps[0] >= 10**9,
                  f"{stream_name}: insufficient samples ({len(stamps)})")
            rate = 10**9 * (len(stamps) - 1) / (stamps[-1] - stamps[0])
            check(475 <= rate <= 525, f"{stream_name}: {rate:.1f} Hz")
            print(f"{stream_name}: {rate:.1f} Hz ({len(stamps)} samples)", flush=True)
            if stream_name == FEEDBACK:
                check(all(all(sample.fresh) for sample in samples), "Stale nominal feedback")
                for joint in range(JOINTS):
                    received = {nsec(sample.received_at[joint]) for sample in samples}
                    check(len(received) >= 500, f"Motor {joint}: {len(received)} unique replies")
                    received_rate = 10**9 * (len(received) - 1) / (max(received) - min(received))
                    check(475 <= received_rate <= 525,
                          f"Motor {joint}: {received_rate:.1f} Hz unique feedback timestamps")

    def close(self):
        self.goal = None
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()


def exercise(probe, bag_dir):
    script("motor_enable", "start", "--sim")
    held_pose = [item["q"] for item in status("HOLD", active=False)["feedback"]]
    verify_session_lock(held=True)
    bag_start = script("motion_control", "start")
    waiting = probe.wait_state("WAITING_COMMAND")
    check(all(waiting.fresh), "Initial feedback is stale")
    check(all(nsec(stamp) > 0 for stamp in waiting.received_at), "Missing receive timestamps")
    assert_pose(waiting.q, held_pose, "Initial position without a command")
    assert_command_holds(probe.latest_applied(), held_pose, "Before first command")

    # The probe can see WAITING_COMMAND before the recorder has matched
    # the driver's publishers. Exercise the wait state for a full window.
    time.sleep(0.4)
    # The simulated arm moves at most 0.8 rad/s. Request a larger legal J2
    # step and check a time-matched dispatch while the encoder still lags.
    probe.goal = list(held_pose)
    probe.goal[1] = 0.60
    probe.wait_state("CONTROL")
    reached = wait_for(lambda: next((m for m in list(probe.applied)
                                     if abs(m.q[1] - 0.60) < 1e-6), None),
                       "J2 dispatched the requested position")
    wait_for(lambda: nsec(probe.feedback[-1].stamp) >= nsec(reached.stamp), "paired J2 feedback")
    measured = min(list(probe.feedback), key=lambda m: abs(nsec(m.stamp) - nsec(reached.stamp)))
    check(abs(nsec(measured.stamp) - nsec(reached.stamp)) < 5_000_000, "J2 time pairing")
    check(reached.q[1] - measured.q[1] > 0.25, "J2 position was clipped against feedback")
    print(f"Verified J2 dispatch {reached.q[1]:.3f} rad at encoder {measured.q[1]:.3f} rad",
          flush=True)
    probe.goal = [0.10] + held_pose[1:]
    probe.wait_state("CONTROL")
    probe.check_rates()
    moved = probe.feedback[-1].q[0]
    check(moved - held_pose[0] > 0.04, f"Joint 0 failed to move: {moved}")
    latest = probe.latest_applied()
    check(abs(latest.dq[0]) > 1e-6 and abs(latest.tau[0]) > 1e-6,
          "Requested velocity and torque feed-forward did not pass through")
    status("CONTROL", active=True)
    script("motion_control", "stop")
    stopped = [item["q"] for item in status("HOLD", active=False)["feedback"]]
    verify_session_lock(held=True)
    probe.goal = [-0.10] + held_pose[1:]
    time.sleep(0.3)
    assert_pose([item["q"] for item in status("HOLD", active=False)["feedback"]],
                stopped, "Motion stopped while incoming commands continued")
    probe.goal = None
    verify_bag(bag_start, {"WAITING_COMMAND", "CONTROL"}, bag_dir)
    print("Verified enable, wait, motion, and stop-while-holding", flush=True)

    bag_start = script("motion_control", "start")
    probe.wait_state("WAITING_COMMAND")
    probe.goal = [0.20] + held_pose[1:]
    probe.wait_state("CONTROL")
    time.sleep(0.15)
    probe.goal = None
    disconnected = probe.wait_state("FAULT_HOLD")
    check(bool(disconnected.fault_reason), "Command-loss fault has no reason")
    status("FAULT_HOLD", active=True)
    time.sleep(0.04)
    assert_command_holds(probe.latest_applied(), disconnected.q, "Command-loss hold")
    probe.goal = [-0.10] + held_pose[1:]
    time.sleep(0.3)
    fault_still_holds = probe.wait_state("FAULT_HOLD")
    assert_pose(fault_still_holds.q, disconnected.q, "Hold after command stream resumed")
    probe.goal = None
    script("motion_control", "stop")
    status("HOLD", active=False)
    verify_bag(bag_start, {"CONTROL", "FAULT_HOLD"}, bag_dir)
    print(f"Verified latched command-loss fault: {disconnected.fault_reason}", flush=True)

    bag_start = script("motion_control", "start")
    probe.wait_state("WAITING_COMMAND")
    probe.goal = [0.05] + held_pose[1:]
    probe.wait_state("CONTROL")
    probe.transition("sim_drop_feedback_0")
    feedback_fault = probe.wait_state("FAULT_HOLD")
    check(not feedback_fault.fresh[0] and all(feedback_fault.fresh[1:]),
          f"Unexpected motor health after injected fault: {feedback_fault.fresh}")
    check(bool(feedback_fault.fault_reason)
          and feedback_fault.fault_reason != disconnected.fault_reason,
          "Motor-feedback fault and command-loss fault have the same reason")
    health = status("FAULT_HOLD", active=True)
    check(not health["feedback"][0]["fresh"] and health["feedback"][0]["age_ms"] > 0, health)
    check(nsec(probe.feedback[-1].received_at[0]) == nsec(feedback_fault.received_at[0]),
          "Repeated stale replies appeared to have new receive timestamps")
    assert_command_holds(probe.latest_applied(), feedback_fault.q, "Stale-feedback hold")
    unconfirmed = script("motion_control", "fault_reset", expected_exit=1)
    check("unconfirmed" in unconfirmed, unconfirmed)
    check(not status("FAULT_HOLD", active=True)["feedback"][0]["fresh"],
          "Clearing faults must not mask lost feedback")
    probe.transition("sim_restore_feedback")
    wait_for(lambda: all(probe.feedback[-1].fresh), "simulated feedback restored")
    recovered = probe.wait_state("FAULT_HOLD")
    assert_pose(recovered.q, feedback_fault.q, "Hold after feedback recovery")
    probe.transition("sim_drop_feedback_0")
    wait_for(lambda: not probe.feedback[-1].fresh[0], "feedback dropped a second time")
    probe.goal = None
    script("motion_control", "stop")
    stop_fault = status("FAULT_HOLD", active=False)
    check(not stop_fault["feedback"][0]["fresh"], stop_fault)
    probe.transition("sim_restore_feedback")
    verify_bag(bag_start, {"CONTROL", "FAULT_HOLD"}, bag_dir)
    print(f"Verified latched stale-feedback fault: {feedback_fault.fault_reason}", flush=True)

    wait_for(lambda: json.loads(script("motion_control", "status"))["feedback"][0]["fresh"],
             "healthy feedback after restoring the simulated link")
    bag_start = script("motion_control", "start")
    probe.wait_state("WAITING_COMMAND")
    probe.goal = [0.02] + held_pose[1:]
    probe.wait_state("CONTROL")
    probe.transition("sim_motor_fault_0")
    motor_fault = probe.wait_state("FAULT_HOLD")
    check(motor_fault.error_code[0] != 0, "Missing injected fault code")
    reset = script("motion_control", "fault_reset")
    check("5 rounds, 20 ms interval" in reset, reset)
    cleared = status("FAULT_HOLD", active=True)
    check(all(motor["healthy"] for motor in cleared["feedback"]), cleared)
    probe.goal = [0.20] + held_pose[1:]
    time.sleep(0.2)
    assert_command_holds(probe.latest_applied(), motor_fault.q, "Hold after motor fault reset")
    probe.goal = None
    script("motion_control", "stop")
    status("HOLD", active=False)
    verify_bag(bag_start, {"CONTROL", "FAULT_HOLD"}, bag_dir)
    print("Verified fault_reset clears the motor code and preserves the motion latch", flush=True)

    # The simulated motor does not model gravity. Inspect the actual output
    # reference, including immediately after an explicit stop/start handshake.
    probe.transition("start")
    probe.wait_state("WAITING_COMMAND")
    probe.loaded = True
    probe.goal = [0., 0., 0., -0.10] + held_pose[4:]
    probe.wait_state("CONTROL")
    wait_for(lambda: abs(probe.latest_applied().q[3] + .10) < 1e-6, "J4 loaded target")
    probe.goal = None
    probe.wait_state("FAULT_HOLD")
    wait_for(lambda: probe.latest_applied().tau[3] == 0., "J4 static hold")
    def check_latch():
        cmd = probe.latest_applied()
        check(abs(cmd.q[3] + .125) < 1e-6 and cmd.kd[3] == 1. and cmd.kp[3] == 60.
              and cmd.dq[3] == cmd.tau[3] == 0., f"J4 lost support: {cmd}")
    check_latch()
    probe.transition("stop")
    previous = nsec(probe.latest_applied().stamp)
    probe.transition("start")
    probe.wait_state("WAITING_COMMAND")
    wait_for(lambda: nsec(probe.latest_applied().stamp) > previous, "new hold publication")
    check_latch()
    probe.transition("sim_drop_feedback_3")
    probe.wait_state("FAULT_HOLD")
    check_latch()
    probe.transition("sim_restore_feedback")
    wait_for(lambda: all(probe.feedback[-1].fresh), "J4 recovery")
    check_latch()
    probe.transition("stop")
    print("Verified loaded J4 latch across timeout, stop/start and feedback loss", flush=True)

    # Measured gravity at 20 s in the December 10 teleoperation bag. Only
    # the registered publisher can dispatch it and carry it into static hold.
    probe.transition("start")
    probe.wait_state("WAITING_COMMAND")
    probe.loaded = False
    probe.gravity_j2 = -7.002
    probe.goal = list(probe.feedback[-1].q)
    time.sleep(.15)
    check(probe.feedback[-1].state == "WAITING_COMMAND", "unregistered high torque accepted")
    endpoints = probe.node.get_publishers_info_by_topic(COMMAND)
    endpoint = next(e for e in endpoints if e.node_name == probe.node.get_name())
    probe.transition("gravity_source:" + bytes(endpoint.endpoint_gid).hex())
    probe.wait_state("CONTROL")
    wait_for(lambda: abs(probe.latest_applied().tau[1] + 7.002) < 1e-5, "direct J2 gravity")
    check(abs(probe.latest_applied().q[1] - probe.goal[1]) < 1e-5, "J2 gravity changed q_ref")
    probe.goal = None
    probe.wait_state("FAULT_HOLD")
    time.sleep(.05)
    check(abs(probe.latest_applied().tau[1] + 7.002) < 1e-5, "gravity lost on command timeout")
    probe.transition("stop")
    print("Verified registered gravity dispatch and fault hold", flush=True)

    script("motor_enable", "stop")
    wait_for(lambda: not probe.client.service_is_ready(), "driver shutdown after disable")
    verify_session_lock(held=False)
    print("Verified disable and driver shutdown", flush=True)


def main():
    import rclpy

    run_root = DRIVERS / ".acceptance"
    run_root.mkdir(exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="sim-", dir=run_root))
    bag_dir = run / "bags"
    os.environ.update(
        ROS_DOMAIN_ID=str(50 + secrets.randbelow(50)),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        ROS_HOME=str(run / "ros-home"),
        ROS_LOG_DIR=str(run / "logs"),
        R1_RUN_DIR=str(run / "state"),
        R1_BAG_DIR=str(bag_dir),
        R1_HARDWARE_LOCK=str(run / "hardware.lock"),
    )
    print(f"Artifacts: {run}", flush=True)
    rclpy.init()
    probe = RosProbe()
    try:
        check(not probe.client.wait_for_service(timeout_sec=0.5),
              "ROS domain already has an active arm driver")
        try:
            exercise(probe, bag_dir)
        except BaseException:
            probe.goal = None
            for name in ("motion_control", "motor_enable"):
                try:
                    script(name, "stop")
                except (AssertionError, subprocess.SubprocessError) as exc:
                    print(f"Cleanup: {exc}", flush=True)
            raise
    finally:
        probe.close()
        rclpy.shutdown()
    print("Simulation acceptance passed", flush=True)


if __name__ == "__main__":
    main()
