#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan


class LiDARRelay(Node):

    def __init__(self):
        super().__init__('lidar_relay')

        self.publisher = self.create_publisher(
            LaserScan,
            '/drone/sensors/lidar',
            10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/world/search_world/model/search_drone/link/lidar_link/sensor/lidar/scan',
            self.lidar_callback,
            10
        )

    def lidar_callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = LiDARRelay()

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
