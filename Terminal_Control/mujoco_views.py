#!/usr/bin/env python3
"""Show time-aligned published commands and motor feedback in two MuJoCo windows."""

import argparse
from collections import deque
from dataclasses import dataclass
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

import glfw
import mujoco
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from r1_arm_driver.msg import JointCommand, JointFeedback


COMMAND_TOPIC = "/r1_arm/command"
APPLIED_TOPIC = "/r1_arm/applied_command"
FEEDBACK_TOPIC = "/r1_arm/feedback"
ARM_JOINTS = tuple(f"J{index}" for index in range(1, 8))
FINGER_JOINTS = ("Joint_finger_1", "Joint_finger_2")
SDK_GRIPPER_STROKE = 0.044  # metres
STALE_S = 0.25
STALE_NS = int(STALE_S * 1e9)


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def positions(values):
    candidate = tuple(values)
    return candidate if len(candidate) == 8 and all(map(math.isfinite, candidate)) else None


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    arrived: float
    q: tuple
    state: str = ""
    source: str = ""


class Streams(Node):
    def __init__(self):
        super().__init__("terminal_control_mujoco_views")
        self.lock = threading.Lock()
        self.commands = deque(maxlen=256)
        self.applied = deque(maxlen=64)
        self.feedback = None
        self.feedback_issue = "Waiting for feedback"
        self.create_subscription(JointCommand, COMMAND_TOPIC, self.on_command, 20)
        self.create_subscription(JointCommand, APPLIED_TOPIC, self.on_applied, 20)
        self.create_subscription(JointFeedback, FEEDBACK_TOPIC, self.on_feedback, 20)

    def on_command(self, message):
        self.record_command(message, self.commands, COMMAND_TOPIC)

    def on_applied(self, message):
        self.record_command(message, self.applied, APPLIED_TOPIC)

    def record_command(self, message, queue, source):
        q = positions(message.q)
        stamp = ns(message.stamp)
        if q is not None and stamp > 0:
            with self.lock:
                queue.append(Sample(stamp, time.monotonic(), q, source=source))

    def on_feedback(self, message):
        q = positions(message.q)
        received_at = [ns(stamp) for stamp in message.received_at]
        stamp = min(received_at, default=0)
        reason = ""
        if q is None or stamp <= 0 or not all(message.fresh):
            reason = "Stale or incomplete motor feedback"
        elif any(message.timeout) or any(message.error_code):
            reason = f"Motor fault: {message.fault_reason or message.state}"
        with self.lock:
            self.feedback_issue = reason
            if q is not None and stamp > 0 and all(message.fresh):
                self.feedback = Sample(stamp, time.monotonic(), q, message.state, FEEDBACK_TOPIC)

    def snapshot(self, now):
        with self.lock:
            feedback = self.feedback
            issue = self.feedback_issue
            newest_command = self.commands[-1] if self.commands else None
            # Evaluate both panes at the oldest receive timestamp in the
            # coherent feedback snapshot, never pairing with a later command.
            matching = max(
                (sample for sample in self.commands if feedback and sample.stamp_ns <= feedback.stamp_ns),
                key=lambda sample: sample.stamp_ns,
                default=None,
            )
            # The driver holds its latched pose before the controller has
            # published anything. Never label that pose as a published target.
            if matching is None and feedback and feedback.state == "WAITING_COMMAND":
                matching = next((s for s in reversed(self.applied)
                                 if 0 <= feedback.stamp_ns - s.stamp_ns <= STALE_NS
                                 and now - s.arrived <= STALE_S), None)
        if feedback is None:
            return None, newest_command, issue, "Unpaired" if newest_command else "Waiting for commands"
        if now - feedback.arrived > STALE_S:
            issue = "Feedback stream expired"
        if matching is None:
            return feedback, feedback, issue, issue or "Feedback preview | waiting for command"
        if matching.source == APPLIED_TOPIC:
            return feedback, matching, issue, issue or "Driver hold | waiting for command"
        command_age = feedback.stamp_ns - matching.stamp_ns
        command_issue = "Command stream expired" if (
            command_age > STALE_NS or now - matching.arrived > STALE_S) else ""
        return feedback, matching, issue, command_issue


class ArmView:
    def __init__(self, model_path, camera, title, topic, tint, width, height):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.camera = camera
        self.title = title
        self.topic = topic
        self.arm_indices = [self.model.joint(name).qposadr.item() for name in ARM_JOINTS]
        self.fingers = [
            (self.model.joint(name).qposadr.item(), tuple(self.model.joint(name).range))
            for name in FINGER_JOINTS
        ]
        mask = self.model.geom_group == 1
        self.model.geom_rgba[mask, :3] = self.model.geom_rgba[mask, :3] * 0.56 + tint * 0.44
        self.scene = mujoco.MjvScene(self.model, maxgeom=256)
        self.option = mujoco.MjvOption()
        self.window = glfw.create_window(width, height, title, None, None)
        if not self.window:
            raise RuntimeError(f"Could not create GLFW window: {title}")
        try:
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            self.context = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_150)
            self.previous = glfw.get_cursor_pos(self.window)
            glfw.set_cursor_pos_callback(self.window, self.on_pointer)
            glfw.set_scroll_callback(self.window, self.on_scroll)
            glfw.set_key_callback(self.window, self.on_key)
        except Exception:
            glfw.destroy_window(self.window)
            raise

    def on_key(self, window, key, _scancode, action, _mods):
        if key == glfw.KEY_ESCAPE and action == glfw.PRESS:
            glfw.set_window_should_close(window, True)

    def on_pointer(self, window, x, y):
        dx, dy = x - self.previous[0], y - self.previous[1]
        self.previous = (x, y)
        held = lambda button: glfw.get_mouse_button(window, button) == glfw.PRESS
        shifted = any(glfw.get_key(window, key) == glfw.PRESS
                      for key in (glfw.KEY_LEFT_SHIFT, glfw.KEY_RIGHT_SHIFT))
        if held(glfw.MOUSE_BUTTON_RIGHT):
            action = mujoco.mjtMouse.mjMOUSE_MOVE_H if shifted else mujoco.mjtMouse.mjMOUSE_MOVE_V
        elif held(glfw.MOUSE_BUTTON_LEFT):
            action = mujoco.mjtMouse.mjMOUSE_ROTATE_H if shifted else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        elif held(glfw.MOUSE_BUTTON_MIDDLE):
            action = mujoco.mjtMouse.mjMOUSE_ZOOM
        else:
            return
        height = max(1, glfw.get_window_size(window)[1])
        mujoco.mjv_moveCamera(self.model, action, dx / height, dy / height, self.scene, self.camera)

    def on_scroll(self, _window, _dx, dy):
        mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0.0,
                              -0.06 * dy, self.scene, self.camera)

    def draw(self, sample, issue, pairing_stamp):
        width, height = glfw.get_framebuffer_size(self.window)
        if width <= 0 or height <= 0:
            return
        if sample is not None:
            self.data.qpos[self.arm_indices] = sample.q[:7]
            # The SDK reports one actuator stroke. Two opposed URDF finger
            # translations render a scaled, symmetric visual opening only.
            fraction = max(0.0, min(1.0, sample.q[7] / SDK_GRIPPER_STROKE))
            for index, (lower, upper) in self.fingers:
                self.data.qpos[index] = lower + fraction * (upper - lower)
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
        glfw.make_context_current(self.window)
        viewport = mujoco.MjrRect(0, 0, width, height)
        mujoco.mjv_updateScene(self.model, self.data, self.option, None, self.camera,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        mujoco.mjr_render(viewport, self.scene, self.context)
        sample_stamp = str(sample.stamp_ns) if sample else "-"
        frame_stamp = str(pairing_stamp) if pairing_stamp else "-"
        gripper = f"{sample.q[7] * 1e3:.1f} mm (scaled display)" if sample else "-"
        status = issue or (sample.state if sample and sample.state else "Live")
        source = sample.source if sample and sample.source else self.topic
        mujoco.mjr_overlay(
            mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
            viewport, f"{self.title}\nSource\nStatus\nSample (ns)\nPaired frame (ns)\nGripper",
            f"\n{source}\n{status}\n{sample_stamp}\n{frame_stamp}\n{gripper}", self.context,
        )
        glfw.swap_buffers(self.window)

    def close(self):
        glfw.make_context_current(self.window)
        self.context.free()
        glfw.destroy_window(self.window)


def run_views(model_path, ready_file):
    import numpy as np

    stopping = threading.Event()

    def stop(_signal, _frame):
        stopping.set()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if not glfw.init():
        raise RuntimeError("GLFW could not initialize. Start from a graphical desktop session.")
    views = []
    node = executor = worker = None
    try:
        monitor = glfw.get_primary_monitor()
        mode = glfw.get_video_mode(monitor) if monitor else None
        width = max(350, min(760, (mode.size.width - 60) // 2)) if mode else 680
        height = max(320, min(700, mode.size.height - 135)) if mode else 620
        camera = mujoco.MjvCamera()
        camera.lookat[:] = (0.0, 0.0, 0.29)
        camera.distance = 0.88
        camera.azimuth = 135
        camera.elevation = -24
        views.append(ArmView(model_path, camera, "Command", COMMAND_TOPIC,
                             np.array([1.0, 0.62, 0.29]), width, height))
        views.append(ArmView(model_path, camera, "Feedback | Measured", FEEDBACK_TOPIC,
                             np.array([0.35, 0.70, 1.0]), width, height))
        glfw.set_window_pos(views[0].window, 15, 65)
        glfw.set_window_pos(views[1].window, width + 40, 65)

        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = Streams()
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def receive():
            try:
                while not stopping.is_set() and rclpy.ok():
                    executor.spin_once(timeout_sec=0.05)
            except Exception as error:
                print(f"MuJoCo ROS subscription failed: {error}", file=sys.stderr, flush=True)
                stopping.set()

        worker = threading.Thread(target=receive, name="mujoco_ros_subscriptions")
        worker.start()
        startup = True
        while rclpy.ok() and not stopping.is_set() and not any(
            glfw.window_should_close(view.window) for view in views
        ):
            now = time.monotonic()
            glfw.poll_events()
            feedback, command, feedback_issue, command_issue = node.snapshot(now)
            if startup and (feedback is None or feedback_issue):
                # Do not show MuJoCo's default zero pose or report ready
                # before a healthy, complete first frame is available.
                stopping.wait(0.01)
                continue
            paired_at = feedback.stamp_ns if feedback is not None else None
            views[0].draw(command, command_issue, paired_at)
            views[1].draw(feedback, feedback_issue, paired_at)
            if startup:
                if ready_file is not None:
                    temporary = ready_file.with_name(ready_file.name + f".{os.getpid()}.tmp")
                    temporary.write_text(f"{os.getpid()}\n", encoding="utf-8")
                    temporary.replace(ready_file)
                startup = False
            stopping.wait(max(0.0, 1.0 / 60.0 - (time.monotonic() - now)))
    finally:
        stopping.set()
        if worker is not None:
            worker.join()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for view in reversed(views):
            view.close()
        glfw.terminate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--ready-file", type=Path)
    args = parser.parse_args()
    try:
        run_views(args.model, args.ready_file)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"MuJoCo views: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
