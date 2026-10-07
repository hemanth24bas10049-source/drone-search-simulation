#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry


class OdometryRelay(Node):

    def __init__(self):
        super().__init__('odometry_relay')

        self.publisher = self.create_publisher(
            Odometry,
            '/drone/state/odometry',
            10
        )

        self.subscription = self.create_subscription(
            Odometry,
            '/model/search_drone/odometry',
            self.odometry_callback,
            10
        )

    def odometry_callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = OdometryRelay()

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
