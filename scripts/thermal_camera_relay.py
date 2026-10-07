#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image


class ThermalCameraRelay(Node):

    def __init__(self):
        super().__init__('thermal_camera_relay')

        self.publisher = self.create_publisher(
            Image,
            '/drone/sensors/thermal/image',
            10
        )

        self.subscription = self.create_subscription(
            Image,
            '/thermal_camera',
            self.image_callback,
            10
        )

    def image_callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = ThermalCameraRelay()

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
