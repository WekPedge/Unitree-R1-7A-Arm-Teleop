"""Run the hardware backend against eight emulated motors on a private Linux PTY."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import pty
import secrets
import select
import struct
import subprocess
import tempfile
import threading
import time
import tty

import rclpy
from ament_index_python.packages import get_package_prefix
from r1_arm_driver.msg import JointCommand
from r1_arm_driver.srv import Transition


def feedback_packet(joint, mode):
    # SDK MotorData_hg: CRC32-MPEG2 over five little-endian words after the header.
    payload = bytes([joint | (mode << 4)]) + bytes(19)
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", payload):
        crc ^= word
        for _ in range(32):
            crc = ((crc << 1) ^ (0x04C11DB7 if crc & 0x80000000 else 0)) & 0xFFFFFFFF
    return b"\xfc\xee" + payload + struct.pack("<I", crc)


def reply_to_commands(master, done):
    replies = [[feedback_packet(joint, mode) for mode in (0, 1)] for joint in range(8)]
    pending = bytearray()
    while not done.is_set():
        if not select.select([master], [], [], 0.05)[0]:
            continue
        pending.extend(os.read(master, 4096))
        while len(pending) >= 20:
            assert pending[:2] == b"\xfe\xee", "Unexpected SDK control packet"
            joint, mode = pending[2] & 15, (pending[2] >> 4) & 7
            del pending[:20]
            if mode in (0, 1):
                os.write(master, replies[joint][mode])


def stop_driver(process):
    process.terminate()
    try:
        process.wait(timeout=4)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def exercise(binary):
    prefix = "/slow_bus_" + secrets.token_hex(6)
    remaps = []
    for topic in ("command", "feedback", "applied_command", "transition"):
        remaps += ["-r", f"/r1_arm/{topic}:={prefix}/{topic}"]
    with tempfile.TemporaryDirectory() as tmp, ExitStack() as cleanup:
        os.environ.update(ROS_DOMAIN_ID=str(100 + secrets.randbelow(50)),
                          ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=tmp)
        master, slave = pty.openpty()
        cleanup.callback(os.close, master)
        cleanup.callback(os.close, slave)
        tty.setraw(slave)
        # Give only the fake-bus driver a larger timer slack. The SDK's eight
        # inter-packet sleeps then overrun the 2 ms period, as on a busy bus.
        driver = subprocess.Popen([
            "bash", "-ec", 'echo 500000 > /proc/self/timerslack_ns; exec "$@"', "slow_bus",
            str(binary), "--ros-args", "-p", "sim:=false", "-p", f"port:={os.ttyname(slave)}",
            "-p", "rate_hz:=500", *remaps,
        ])
        done = threading.Event()
        responder = threading.Thread(target=reply_to_commands, args=(master, done))
        responder.start()
        cleanup.callback(responder.join)
        cleanup.callback(done.set)
        cleanup.callback(stop_driver, driver)
        rclpy.init(args=[])
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("slow_bus_probe", enable_rosout=False)
        cleanup.callback(node.destroy_node)
        client = node.create_client(Transition, prefix + "/transition")
        publisher = node.create_publisher(JointCommand, prefix + "/command", 8)
        assert client.wait_for_service(timeout_sec=5), "Emulated driver missing"

        status_times = []

        def transition(action):
            start = time.monotonic()
            future = client.call_async(Transition.Request(action=action))
            rclpy.spin_until_future_complete(node, future, timeout_sec=1)
            assert future.done(), f"Timed out waiting for {action!r} on the emulated bus"
            reply = future.result()
            assert reply.success, reply.message
            if action == "status":
                status_times.append(time.monotonic() - start)
                return json.loads(reply.message)
            return reply.message

        assert transition("enable") == "HOLD"
        time.sleep(0.3)
        first = transition("status")
        assert first["state"] == "HOLD" and first["missed_periods"] > 0, first
        assert transition("start") == "WAITING_COMMAND"
        assert transition("status")["state"] == "WAITING_COMMAND"

        def send_command():
            hold = JointCommand()
            hold.stamp = node.get_clock().now().to_msg()
            publisher.publish(hold)

        timer = node.create_timer(0.01, send_command)
        deadline = time.monotonic() + 2
        while transition("status")["state"] != "CONTROL":
            assert time.monotonic() < deadline, "Commands did not reach the emulated driver"
        for _ in range(25):
            report = transition("status")
            assert report["state"] == "CONTROL" and all(j["healthy"] for j in report["feedback"])
        assert report["cycles"] > first["cycles"] and report["missed_periods"] > first["missed_periods"]
        assert transition("stop") == "HOLD"
        timer.cancel()
        assert "verified on 8 motors" in transition("fault_reset")
        assert transition("disable") == "DISABLED"
        print(f"{len(status_times)} status replies, slowest {max(status_times)*1000:.1f} ms, "
              f"{report['missed_periods'] - first['missed_periods']} missed periods during test")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    installed = Path(get_package_prefix("r1_arm_driver")) / "lib/r1_arm_driver/arm_driver"
    parser.add_argument("--driver", type=Path, default=installed)
    exercise(parser.parse_args().driver.resolve(strict=True))
