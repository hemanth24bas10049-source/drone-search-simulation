#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray
from std_msgs.msg import Float32


class UWBRange(Node):

    def __init__(self):
        super().__init__('uwb_range')

        # Fixed UWB anchor position in the Gazebo world
        self.anchor_x = 5.0
        self.anchor_y = 5.0
        self.anchor_z = 2.0

        self.publisher = self.create_publisher(
            Float32,
            '/drone/sensors/uwb/range',
            10
        )

        self.subscription = self.create_subscription(
            PoseArray,
            '/model/search_drone/pose',
            self.pose_callback,
            10
        )

        self.drone_x = None
        self.drone_y = None
        self.drone_z = None

        self.timer = self.create_timer(
            0.1,
            self.publish_range
        )

    def pose_callback(self, msg):

        if len(msg.poses) == 0:
            return

        pose = msg.poses[0]

        self.drone_x = pose.position.x
        self.drone_y = pose.position.y
        self.drone_z = pose.position.z

    def publish_range(self):

        if self.drone_x is None:
            return

        dx = self.drone_x - self.anchor_x
        dy = self.drone_y - self.anchor_y
        dz = self.drone_z - self.anchor_z

        distance = math.sqrt(
            dx * dx +
            dy * dy +
            dz * dz
        )

        msg = Float32()
        msg.data = float(distance)

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = UWBRange()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
