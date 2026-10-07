#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu


class IMURelay(Node):

    def __init__(self):
        super().__init__('imu_relay')

        self.publisher = self.create_publisher(
            Imu,
            '/drone/sensors/imu',
            10
        )

        self.subscription = self.create_subscription(
            Imu,
            '/world/search_world/model/search_drone/link/base_link/sensor/imu/imu',
            self.imu_callback,
            10
        )

    def imu_callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = IMURelay()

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
