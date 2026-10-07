#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray
from std_msgs.msg import Float32


class CO2Sensor(Node):

    def __init__(self):
        super().__init__('co2_sensor')

        # CO2 source position in the Gazebo world
        self.source_x = -4.0
        self.source_y = -4.0
        self.source_z = 1.5

        # CO2 concentration parameters
        self.ambient_ppm = 400.0
        self.peak_ppm = 2000.0
        self.spread = 2.5

        self.drone_x = None
        self.drone_y = None
        self.drone_z = None

        self.publisher = self.create_publisher(
            Float32,
            '/drone/sensors/co2/concentration',
            10
        )

        self.subscription = self.create_subscription(
            PoseArray,
            '/model/search_drone/pose',
            self.pose_callback,
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.publish_co2
        )

    def pose_callback(self, msg):

        if len(msg.poses) == 0:
            return

        pose = msg.poses[0]

        self.drone_x = pose.position.x
        self.drone_y = pose.position.y
        self.drone_z = pose.position.z

    def publish_co2(self):

        if self.drone_x is None:
            return

        dx = self.drone_x - self.source_x
        dy = self.drone_y - self.source_y
        dz = self.drone_z - self.source_z

        distance_squared = (
            dx * dx +
            dy * dy +
            dz * dz
        )

        # Gaussian concentration model
        concentration = (
            self.ambient_ppm
            + self.peak_ppm * math.exp(
                -distance_squared /
                (2.0 * self.spread * self.spread)
            )
        )

        msg = Float32()
        msg.data = float(concentration)

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = CO2Sensor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
