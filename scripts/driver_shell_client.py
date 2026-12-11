import argparse
import sys
import time

import rclpy
from r1_arm_driver.srv import Transition


TOPICS = ("/r1_arm/command", "/r1_arm/applied_command", "/r1_arm/feedback")


def request_transition(node, action):
    client = node.create_client(Transition, "/r1_arm/transition")
    if not client.wait_for_service(timeout_sec=7.0):
        raise RuntimeError("Driver transition service is unavailable.")
    request = Transition.Request(action=action)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=7.0)
    if not future.done():
        raise RuntimeError(f"Driver did not acknowledge {action!r}.")
    response = future.result()
    print(response.message, file=sys.stdout if response.success else sys.stderr)
    return 0 if response.success else 1


def wait_for_recorder(node, recorder):
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        pending = [
            topic for topic in TOPICS
            if not any(endpoint.node_name == recorder
                       for endpoint in node.get_subscriptions_info_by_topic(topic))
        ]
        if not pending:
            return 0
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(f"Recorder did not subscribe to: {', '.join(pending)}.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("operation", choices=("transition", "wait-recorder"))
    parser.add_argument("argument")
    args = parser.parse_args()

    rclpy.init(args=[])
    node = rclpy.create_node("r1_arm_script_client", enable_rosout=False)
    try:
        if args.operation == "transition":
            return request_transition(node, args.argument)
        return wait_for_recorder(node, args.argument)
    except Exception as error:
        print(error, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
