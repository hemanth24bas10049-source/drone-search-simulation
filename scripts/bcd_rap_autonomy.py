#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32


class BCDRAPAutonomy(Node):

    def __init__(self):
        super().__init__('bcd_rap_autonomy')

        # Sensor data
        self.lidar_data = None
        self.odometry_data = None
        self.communication_connected = None
        self.structural_motion = None
        self.co2_concentration = None
        self.uwb_range = None

        # Sensor subscriptions
        self.create_subscription(
            LaserScan,
            '/drone/sensors/lidar',
            self.lidar_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/drone/state/odometry',
            self.odometry_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/drone/communication/healthy',
            self.communication_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/drone/sensors/mimo/structural_motion',
            self.structural_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/drone/sensors/co2/concentration',
            self.co2_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/drone/sensors/uwb/range',
            self.uwb_callback,
            10
        )

        # Motion publisher is created, but no commands are sent yet.
        self.velocity_publisher = self.create_publisher(
            __import__('geometry_msgs.msg', fromlist=['Twist']).Twist,
            '/drone/cmd/velocity',
            10
        )

        self.create_timer(2.0, self.status_callback)

        self.get_logger().info(
            'BCD-RAP autonomy node started in SENSOR-MONITORING MODE.'
        )
        self.get_logger().info(
            'Drone movement is disabled in this implementation stage.'
        )

    def lidar_callback(self, msg):
        self.lidar_data = msg

    def odometry_callback(self, msg):
        self.odometry_data = msg

    def communication_callback(self, msg):
        self.communication_connected = msg.data

    def structural_callback(self, msg):
        self.structural_motion = msg.data

    def co2_callback(self, msg):
        self.co2_concentration = msg.data

    def uwb_callback(self, msg):
        self.uwb_range = msg.data

    def status_callback(self):
        if self.lidar_data is not None:
            valid_ranges = [
                r for r in self.lidar_data.ranges
                if math.isfinite(r)
                and self.lidar_data.range_min <= r <= self.lidar_data.range_max
            ]
            lidar_status = f'{len(valid_ranges)} valid readings'
        else:
            lidar_status = 'WAITING'

        if self.odometry_data is not None:
            position = self.odometry_data.pose.pose.position
            position_status = (
                f'x={position.x:.2f}, y={position.y:.2f}, z={position.z:.2f}'
            )
        else:
            position_status = 'WAITING'

        comm_status = (
            'CONNECTED' if self.communication_connected is True
            else 'DISCONNECTED' if self.communication_connected is False
            else 'WAITING'
        )

        structural_status = (
            str(self.structural_motion)
            if self.structural_motion is not None else 'WAITING'
        )

        co2_status = (
            f'{self.co2_concentration:.3f}'
            if self.co2_concentration is not None else 'WAITING'
        )

        uwb_status = (
            f'{self.uwb_range:.2f} m'
            if self.uwb_range is not None else 'WAITING'
        )

        self.get_logger().info(
            f'SENSORS | LiDAR: {lidar_status} | '
            f'Position: {position_status} | '
            f'Communication: {comm_status} | '
            f'Structural motion: {structural_status} | '
            f'CO2: {co2_status} | UWB: {uwb_status}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = BCDRAPAutonomy()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
