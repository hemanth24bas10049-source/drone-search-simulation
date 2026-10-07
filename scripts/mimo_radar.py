#!/usr/bin/env python3

import math
import random

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, Float32


class MIMORadar(Node):

    def __init__(self):
        super().__init__('mimo_radar')

        # Simulated radar parameters
        self.detection_range = 10.0
        self.motion_threshold = 0.03

        # Simulated structural movement parameters
        self.base_motion = 0.0
        self.motion_amplitude = 0.08
        self.motion_frequency = 0.15

        # Time used by the simulated Doppler model
        self.simulation_time = 0.0

        # Structural motion status
        self.publisher = self.create_publisher(
            Bool,
            '/drone/sensors/mimo/structural_motion',
            10
        )

        # Simulated Doppler radial velocity
        self.velocity_publisher = self.create_publisher(
            Float32,
            '/drone/sensors/mimo/radial_velocity',
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.update_radar
        )

    def update_radar(self):

        dt = 0.1
        self.simulation_time += dt

        # Simulated structural radial velocity
        structural_velocity = (
            self.motion_amplitude
            * math.sin(
                2.0
                * math.pi
                * self.motion_frequency
                * self.simulation_time
            )
        )

        # Small measurement noise
        noise = random.gauss(0.0, 0.005)

        measured_velocity = (
            self.base_motion
            + structural_velocity
            + noise
        )

        # Publish simulated Doppler velocity
        velocity_msg = Float32()
        velocity_msg.data = float(measured_velocity)

        self.velocity_publisher.publish(velocity_msg)

        # Detect unexpected structural motion
        motion_detected = (
            abs(measured_velocity)
            >= self.motion_threshold
        )

        motion_msg = Bool()
        motion_msg.data = motion_detected

        self.publisher.publish(motion_msg)


def main(args=None):

    rclpy.init(args=args)

    node = MIMORadar()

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
