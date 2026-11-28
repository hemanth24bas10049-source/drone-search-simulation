#!/usr/bin/env python3
import importlib.util
import time
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

spec = importlib.util.spec_from_file_location(
    "safety_command_gate",
    "/home/hemanth/drone_search_sim/scripts/safety_command_gate.py"
)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
SafetyCommandGate = module.SafetyCommandGate


class MockPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def check(condition, description):
    if condition:
        print(f"PASS: {description}")
    else:
        print(f"FAIL: {description}")
        raise AssertionError(description)


def zero(msg):
    return all(value == 0.0 for value in [
        msg.linear.x, msg.linear.y, msg.linear.z,
        msg.angular.x, msg.angular.y, msg.angular.z
    ])


def authorize(node):
    safety = String()
    safety.data = 'NORMAL'
    communication = Bool()
    communication.data = True
    node.safety_callback(safety)
    node.communication_callback(communication)


def main():
    rclpy.init()
    node = SafetyCommandGate()
    node.authorized_publisher = MockPublisher()

    try:
        # 1. Authorized command and velocity limits
        authorize(node)
        msg = Twist()
        msg.linear.x = 8.0
        msg.linear.y = -7.0
        msg.angular.z = 4.0
        node.command_callback(msg)

        output = node.authorized_publisher.messages[-1]
        check(output.linear.x == 5.0, "Positive linear velocity clamped")
        check(output.linear.y == -5.0, "Negative linear velocity clamped")
        check(output.angular.z == 3.0, "Angular velocity clamped")
        check(node.command_active, "Authorized command marked active")

        # 2. Reject command when safety state is FAULT
        safety = String()
        safety.data = 'FAULT'
        node.safety_callback(safety)
        msg = Twist()
        msg.linear.x = 1.0
        before = len(node.authorized_publisher.messages)
        node.command_callback(msg)
        check(len(node.authorized_publisher.messages) == before + 1,
              "Unauthorized command produces stop request")
        check(zero(node.authorized_publisher.messages[-1]),
              "Unauthorized command outputs zero velocity")
        check(not node.command_active, "Rejected command is inactive")

        # 3. Reject NaN
        authorize(node)
        msg = Twist()
        msg.linear.x = float('nan')
        before = len(node.authorized_publisher.messages)
        node.command_callback(msg)
        check(len(node.authorized_publisher.messages) == before + 1,
              "NaN command rejected")
        check(zero(node.authorized_publisher.messages[-1]),
              "NaN rejection outputs zero velocity")

        # 4. Zero command
        authorize(node)
        msg = Twist()
        before = len(node.authorized_publisher.messages)
        node.command_callback(msg)
        check(len(node.authorized_publisher.messages) == before + 1,
              "Zero command publishes stop request")
        check(zero(node.authorized_publisher.messages[-1]),
              "Zero command output is zero")
        check(not node.command_active, "Zero command is inactive")

        # 5. Watchdog timeout
        authorize(node)
        node.command_active = True
        node.last_command_time = time.monotonic() - node.command_timeout - 1
        before = len(node.authorized_publisher.messages)
        node.watchdog_callback()
        check(len(node.authorized_publisher.messages) == before + 1,
              "Watchdog publishes stop after timeout")
        check(zero(node.authorized_publisher.messages[-1]),
              "Watchdog timeout output is zero")
        check(not node.command_active, "Timed-out command is cleared")

        # 6. Communication loss during active command
        authorize(node)
        node.command_active = True
        node.last_command_time = time.monotonic()
        communication = Bool()
        communication.data = False
        node.communication_callback(communication)
        before = len(node.authorized_publisher.messages)
        node.watchdog_callback()
        check(len(node.authorized_publisher.messages) == before + 1,
              "Communication loss stops active command")
        check(zero(node.authorized_publisher.messages[-1]),
              "Communication-loss output is zero")
        check(not node.command_active,
              "Command cleared after communication loss")

        print("\nAll Safety Command Gate tests passed.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
