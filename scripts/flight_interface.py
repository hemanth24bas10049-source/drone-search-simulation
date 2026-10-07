#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist


class FlightInterface(Node):

    def __init__(self):
        super().__init__('flight_interface')

        # Safety limits matching the Gazebo multicopter controller
        self.max_linear_velocity = 5.0
        self.max_angular_velocity = 3.0

        # Algorithm-facing command topic
        self.subscription = self.create_subscription(
            Twist,
            '/drone/cmd/velocity',
            self.velocity_callback,
            10
        )

        # Gazebo-facing command topic
        self.publisher = self.create_publisher(
            Twist,
            '/search_drone/gazebo/command/twist',
            10
        )

    def velocity_callback(self, msg):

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

        self.publisher.publish(command)


def main(args=None):

    rclpy.init(args=args)

    node = FlightInterface()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
