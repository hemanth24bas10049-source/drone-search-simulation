#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, String
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry


class SafetyManager(Node):

    def __init__(self):
        super().__init__('safety_manager')

        # Sensor freshness thresholds (seconds)
        self.imu_timeout = 0.10
        self.lidar_timeout = 0.30
        self.odom_timeout = 0.15

        # Latest message arrival times
        self.last_imu_time = None
        self.last_lidar_time = None
        self.last_odom_time = None

        # Communication status
        self.communication_healthy = False
        self.last_comm_time = None

        # Sensor validation status
        self.imu_valid = False
        self.lidar_valid = False
        self.odom_valid = False

        self.imu_error = 'Waiting for IMU'
        self.lidar_error = 'Waiting for LiDAR'
        self.odom_error = 'Waiting for odometry'

        # Subscribers
        self.create_subscription(
            Imu,
            '/drone/sensors/imu',
            self.imu_callback,
            10
        )

        self.create_subscription(
            LaserScan,
            '/drone/sensors/lidar',
            self.lidar_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/drone/state/odometry',
            self.odom_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/drone/communication/healthy',
            self.communication_callback,
            10
        )

        # Safety state publisher
        self.state_publisher = self.create_publisher(
            String,
            '/drone/safety/state',
            10
        )

        self.previous_state = None

        self.timer = self.create_timer(
            0.05,
            self.evaluate_safety
        )

        self.get_logger().info(
            'Safety Manager started in MONITORING-ONLY MODE. '
            'No movement commands will be generated.'
        )

    @staticmethod
    def finite(values):
        return all(math.isfinite(value) for value in values)

    @staticmethod
    def valid_quaternion(q):
        values = [q.x, q.y, q.z, q.w]

        if not SafetyManager.finite(values):
            return False

        norm = math.sqrt(sum(value * value for value in values))

        return 0.9 <= norm <= 1.1

    def imu_callback(self, msg):
        self.last_imu_time = time.monotonic()

        angular = [
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ]

        acceleration = [
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ]

        valid = (
            msg.header.frame_id == 'search_drone/base_link/imu'
            and self.finite(angular)
            and self.finite(acceleration)
            and self.valid_quaternion(msg.orientation)
        )

        self.imu_valid = valid

        self.imu_error = (
            'OK' if valid else 'Invalid IMU values, orientation or frame'
        )

    def lidar_callback(self, msg):
        self.last_lidar_time = time.monotonic()

        metadata_valid = (
            msg.header.frame_id == 'search_drone/lidar_link/lidar'
            and math.isfinite(msg.angle_min)
            and math.isfinite(msg.angle_max)
            and math.isfinite(msg.angle_increment)
            and msg.angle_increment > 0.0
            and math.isfinite(msg.range_min)
            and math.isfinite(msg.range_max)
            and msg.range_min >= 0.0
            and msg.range_max > msg.range_min
            and len(msg.ranges) >= 350
            and abs((msg.angle_max - msg.angle_min) - 2.0 * math.pi) < 0.05
        )

        valid_returns = [
            value for value in msg.ranges
            if math.isfinite(value)
            and msg.range_min <= value <= msg.range_max
        ]

        scan_valid = (
            metadata_valid
            and len(valid_returns) >= 10
        )

        self.lidar_valid = scan_valid

        self.lidar_error = (
            'OK' if scan_valid
            else 'Invalid LiDAR metadata or insufficient valid returns'
        )

    def odom_callback(self, msg):
        self.last_odom_time = time.monotonic()

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        linear = [
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z
        ]

        angular = [
            msg.twist.twist.angular.x,
            msg.twist.twist.angular.y,
            msg.twist.twist.angular.z
        ]

        position = [p.x, p.y, p.z]

        valid = (
            msg.header.frame_id == 'odom'
            and msg.child_frame_id == 'base_link'
            and self.finite(position)
            and self.finite(linear)
            and self.finite(angular)
            and self.valid_quaternion(q)
        )

        self.odom_valid = valid

        self.odom_error = (
            'OK' if valid
            else 'Invalid odometry values, orientation or frames'
        )

    def communication_callback(self, msg):
        self.last_comm_time = time.monotonic()
        self.communication_healthy = msg.data

    def evaluate_safety(self):

        now = time.monotonic()

        imu_fresh = (
            self.last_imu_time is not None
            and now - self.last_imu_time <= self.imu_timeout
        )

        lidar_fresh = (
            self.last_lidar_time is not None
            and now - self.last_lidar_time <= self.lidar_timeout
        )

        odom_fresh = (
            self.last_odom_time is not None
            and now - self.last_odom_time <= self.odom_timeout
        )

        comm_fresh = (
            self.last_comm_time is not None
            and now - self.last_comm_time <= 0.75
        )

        # Determine safety state
        if not comm_fresh or not self.communication_healthy:
            state = 'COMMUNICATION_LOSS'

        elif not imu_fresh or not lidar_fresh or not odom_fresh:
            state = 'INITIALIZING'
            imu_age = (
                f'{(now - self.last_imu_time)*1000:.1f} ms'
                if self.last_imu_time is not None else 'NO DATA'
            )
            lidar_age = (
                f'{(now - self.last_lidar_time)*1000:.1f} ms'
                if self.last_lidar_time is not None else 'NO DATA'
            )
            odom_age = (
                f'{(now - self.last_odom_time)*1000:.1f} ms'
                if self.last_odom_time is not None else 'NO DATA'
            )

            self.get_logger().warning(
                f'Sensor freshness | IMU: {imu_age} | '
                f'LiDAR: {lidar_age} | Odometry: {odom_age}'
            )

        elif not self.imu_valid or not self.odom_valid:
            state = 'FAULT'

        elif not self.lidar_valid:
            state = 'DEGRADED'

        else:
            state = 'NORMAL'

        # Publish state
        message = String()
        message.data = state
        self.state_publisher.publish(message)

        # Log only state transitions
        if state != self.previous_state:
            self.get_logger().info(
                f'SAFETY STATE: {state} | '
                f'IMU: {self.imu_error} | '
                f'LiDAR: {self.lidar_error} | '
                f'Odometry: {self.odom_error} | '
                f'Communication: {self.communication_healthy}'
            )

            self.previous_state = state


def main(args=None):

    rclpy.init(args=args)

    node = SafetyManager()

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
