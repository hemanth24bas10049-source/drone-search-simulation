#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist

import importlib.util

spec = importlib.util.spec_from_file_location(
    "flight_interface",
    "/home/hemanth/drone_search_sim/scripts/flight_interface.py"
)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
FlightInterface = module.FlightInterface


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


def main():

    rclpy.init()

    node = FlightInterface()

    # Replace the Gazebo-facing publisher with a mock.
    # No test message can reach Gazebo.
    node.publisher = MockPublisher()

    try:
        # Test 1: Velocity clamping
        msg = Twist()
        msg.linear.x = 8.0
        msg.linear.y = -7.0
        msg.angular.z = 4.0

        node.velocity_callback(msg)

        output = node.publisher.messages[-1]

        check(output.linear.x == 5.0, "Positive linear velocity clamped")
        check(output.linear.y == -5.0, "Negative linear velocity clamped")
        check(output.angular.z == 3.0, "Angular velocity clamped")

        # Test 2: Zero velocity does not activate watchdog
        msg = Twist()
        previous_count = len(node.publisher.messages)
        node.velocity_callback(msg)

        check(
            len(node.publisher.messages) == previous_count + 1,
            "Zero command publishes stop request"
        )
        check(
            node.last_command_time is None,
            "Zero command does not activate watchdog"
        )
        check(
            node.watchdog_stopped,
            "Zero command marks watchdog as stopped"
        )

        # Test 2: NaN rejection
        msg = Twist()
        msg.linear.x = float('nan')

        previous_count = len(node.publisher.messages)
        node.velocity_callback(msg)

        check(
            len(node.publisher.messages) == previous_count + 1,
            "NaN command rejected with zero-velocity request"
        )

        output = node.publisher.messages[-1]

        check(
            all(value == 0.0 for value in [
                output.linear.x, output.linear.y, output.linear.z,
                output.angular.x, output.angular.y, output.angular.z
            ]),
            "NaN rejection produces zero velocity"
        )

        # Test 3: Infinity rejection
        msg = Twist()
        msg.angular.y = float('inf')

        previous_count = len(node.publisher.messages)
        node.velocity_callback(msg)

        check(
            len(node.publisher.messages) == previous_count + 1,
            "Infinity command rejected"
        )

        # Test 4: Watchdog timeout
        msg = Twist()
        msg.linear.x = 1.0
        node.velocity_callback(msg)

        node.last_command_time = time.monotonic() - 1.0

        previous_count = len(node.publisher.messages)
        node.watchdog_callback()

        check(
            len(node.publisher.messages) == previous_count + 1,
            "Watchdog publishes zero velocity after timeout"
        )

        output = node.publisher.messages[-1]

        check(
            all(value == 0.0 for value in [
                output.linear.x, output.linear.y, output.linear.z,
                output.angular.x, output.angular.y, output.angular.z
            ]),
            "Watchdog output is zero velocity"
        )

        print("\nAll flight-interface safety tests passed.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
