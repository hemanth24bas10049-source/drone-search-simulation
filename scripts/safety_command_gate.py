#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String


class SafetyCommandGate(Node):

    def __init__(self):
        super().__init__('safety_command_gate')

        # Safety authorization
        self.safety_state = None
        self.communication_healthy = False

        self.last_safety_time = None
        self.last_communication_time = None
        self.last_command_time = None
        self.command_active = False
        self.armed = False

        # Timeouts
        self.safety_timeout = 0.25
        self.communication_timeout = 0.75
        self.command_timeout = 0.5

        # Command limits
        self.max_linear_velocity = 5.0
        self.max_angular_velocity = 3.0

        # Proposed commands from autonomy/manual control
        self.create_subscription(
            Twist,
            '/drone/cmd/proposed_velocity',
            self.command_callback,
            10
        )

        # Safety state from Safety Manager
        self.create_subscription(
            String,
            '/drone/safety/state',
            self.safety_callback,
            10
        )

        # Independent communication health input
        self.create_subscription(
            Bool,
            '/drone/communication/healthy',
            self.communication_callback,
            10
        )

        # Authorized commands for Flight Interface
        self.authorized_publisher = self.create_publisher(
            Twist,
            '/drone/cmd/authorized_velocity',
            10
        )

        self.enable_publisher = self.create_publisher(
            Bool,
            '/search_drone/enable',
            10
        )

        self.create_subscription(
            Bool,
            '/drone/arm_request',
            self.arm_request_callback,
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.watchdog_callback
        )

        self.get_logger().info(
            'Safety Command Gate started. '
            'Commands are blocked until all safety checks pass.'
        )

    def safety_callback(self, msg):
        self.safety_state = msg.data
        self.last_safety_time = time.monotonic()

    def communication_callback(self, msg):
        self.communication_healthy = msg.data
        self.last_communication_time = time.monotonic()

    def publish_zero_velocity(self):
        self.authorized_publisher.publish(Twist())

    def publish_enable(self, enabled):
        msg = Bool()
        msg.data = enabled
        self.enable_publisher.publish(msg)

    def arm_request_callback(self, msg):
        if msg.data and self.authorization_valid():
            self.armed = True
            self.publish_enable(True)
            self.get_logger().warning(
                'Arm request accepted: authorization is valid.'
            )
        else:
            self.armed = False
            self.publish_enable(False)
            self.publish_zero_velocity()
            self.get_logger().warning(
                'Disarmed: request false or authorization unavailable.'
            )

    def authorization_valid(self):

        now = time.monotonic()

        safety_fresh = (
            self.last_safety_time is not None
            and now - self.last_safety_time <= self.safety_timeout
        )

        communication_fresh = (
            self.last_communication_time is not None
            and now - self.last_communication_time
            <= self.communication_timeout
        )

        return (
            safety_fresh
            and communication_fresh
            and self.safety_state == 'NORMAL'
            and self.communication_healthy
        )

    def command_callback(self, msg):

        if not self.authorization_valid() or not self.armed:
            self.get_logger().warning(
                'Command rejected: safety authorization unavailable.'
            )
            self.publish_zero_velocity()
            self.last_command_time = None
            self.command_active = False
            return

        values = [
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
            msg.angular.z
        ]

        if not all(math.isfinite(value) for value in values):
            self.get_logger().error(
                'Invalid command rejected: NaN or infinity detected.'
            )
            self.publish_zero_velocity()
            self.last_command_time = None
            self.command_active = False
            return

        command = Twist()

        command.linear.x = max(
            -self.max_linear_velocity,
            min(msg.linear.x, self.max_linear_velocity)
        )

        command.linear.y = max(
            -self.max_linear_velocity,
            min(msg.linear.y, self.max_linear_velocity)
        )

        command.linear.z = max(
            -self.max_linear_velocity,
            min(msg.linear.z, self.max_linear_velocity)
        )

        command.angular.x = max(
            -self.max_angular_velocity,
            min(msg.angular.x, self.max_angular_velocity)
        )

        command.angular.y = max(
            -self.max_angular_velocity,
            min(msg.angular.y, self.max_angular_velocity)
        )

        command.angular.z = max(
            -self.max_angular_velocity,
            min(msg.angular.z, self.max_angular_velocity)
        )

        if all(value == 0.0 for value in values):
            self.publish_zero_velocity()
            self.last_command_time = None
            self.command_active = False
            return

        # Publish authorized nonzero command
        self.authorized_publisher.publish(command)
        self.last_command_time = time.monotonic()
        self.command_active = True

    def watchdog_callback(self):
        if not self.authorization_valid():
            if self.command_active:
                self.get_logger().warning(
                    'Safety authorization lost. Stopping active command.'
                )

            self.armed = False
            self.publish_enable(False)
            self.publish_zero_velocity()
            self.last_command_time = None
            self.command_active = False
            return

        if not self.armed:
            self.publish_enable(False)
            self.publish_zero_velocity()

        if (
            self.command_active
            and self.last_command_time is not None
        ):
            elapsed = time.monotonic() - self.last_command_time

            if elapsed > self.command_timeout:
                self.get_logger().warning(
                    'Command timeout. Publishing zero velocity.'
                )
                self.publish_zero_velocity()
                self.last_command_time = None
                self.command_active = False


def main(args=None):

    rclpy.init(args=args)
    node = SafetyCommandGate()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            try:
                node.armed = False
                node.publish_enable(False)
                node.publish_zero_velocity()
            except Exception as exc:
                node.get_logger().warning(
                    f'Shutdown stop request could not be published: {exc}'
                )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
