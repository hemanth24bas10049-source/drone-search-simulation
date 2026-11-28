#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class FlightInterface(Node):

    def __init__(self):
        super().__init__('flight_interface')

        # Velocity limits
        self.max_linear_velocity = 5.0
        self.max_angular_velocity = 3.0

        # Watchdog configuration
        self.command_timeout = 0.5
        self.last_command_time = None
        self.watchdog_stopped = False

        # Algorithm-facing command topic
        self.subscription = self.create_subscription(
            Twist,
            '/drone/cmd/authorized_velocity',
            self.velocity_callback,
            10
        )

        # Gazebo-facing command topic
        self.publisher = self.create_publisher(
            Twist,
            '/search_drone/gazebo/command/twist',
            10
        )

        # Check for missing commands every 0.1 seconds
        self.watchdog_timer = self.create_timer(
            0.1,
            self.watchdog_callback
        )

        self.get_logger().info(
            'Flight interface safety protections active. '
            'No movement command generated.'
        )

    def velocity_callback(self, msg):

        values = [
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z
        ]

        # Reject NaN and infinite values
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error(
                'Invalid velocity command rejected.'
            )
            self.publish_zero_velocity()
            self.last_command_time = None
            self.watchdog_stopped = True
            return

        command = Twist()

        # Clamp linear velocity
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

        # Clamp angular velocity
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

        # Treat zero velocity as a stop request
        if all(value == 0.0 for value in values):
            self.publish_zero_velocity()
            self.last_command_time = None
            self.watchdog_stopped = True
            return

        # Publish nonzero authorized command
        self.publisher.publish(command)
        self.last_command_time = time.monotonic()
        self.watchdog_stopped = False

    def publish_zero_velocity(self):
        self.publisher.publish(Twist())

    def watchdog_callback(self):

        if self.last_command_time is None:
            return

        elapsed = time.monotonic() - self.last_command_time

        if elapsed > self.command_timeout:
            if not self.watchdog_stopped:
                self.get_logger().warning(
                    'Command timeout detected. '
                    'Publishing zero-velocity request.'
                )

            self.publish_zero_velocity()
            self.watchdog_stopped = True
            self.last_command_time = None
    def stop_interface(self):
        try:
            if rclpy.ok():
                self.publish_zero_velocity()
                self.get_logger().warning(
                    'Interface shutting down: '
                    'zero-velocity request published.'
                )
        except Exception as error:
            self.get_logger().error(
                f'Shutdown publication failed: {error}'
            )


def main(args=None):

    rclpy.init(args=args)
    node = FlightInterface()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_interface()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
