#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt32, Bool


class CommunicationMonitor(Node):

    def __init__(self):
        super().__init__('communication_monitor')

        self.declare_parameter('heartbeat_timeout', 0.5)
        self.declare_parameter('check_interval', 0.05)

        self.heartbeat_timeout = (
            self.get_parameter('heartbeat_timeout')
            .get_parameter_value().double_value
        )

        check_interval = (
            self.get_parameter('check_interval')
            .get_parameter_value().double_value
        )

        self.last_sequence = None
        self.last_heartbeat_time = None
        self.communication_healthy = False
        self.recovery_candidates = 0

        self.invalid_sequence_count = 0
        self.timeout_event_count = 0

        self.subscription = self.create_subscription(
            UInt32,
            '/drone/communication/heartbeat',
            self.heartbeat_callback,
            10
        )

        self.publisher = self.create_publisher(
            Bool,
            '/drone/communication/healthy',
            10
        )

        self.timer = self.create_timer(
            check_interval,
            self.monitor_callback
        )

        self.get_logger().info(
            'Communication monitor started. '
            'Waiting for ground-station heartbeat.'
        )

    def heartbeat_callback(self, msg):

        now = time.monotonic()
        sequence = msg.data

        # Accept the first heartbeat or a new stream
        # after a confirmed communication timeout.
        if self.last_sequence is None:

            self.last_sequence = sequence
            self.last_heartbeat_time = now
            self.recovery_candidates = 1
            return

        difference = (
            sequence - self.last_sequence
        ) % (2**32)

        if difference == 0 or difference >= 2**31:

            self.invalid_sequence_count += 1

            self.get_logger().warning(
                'Duplicate or out-of-order heartbeat rejected.'
            )
            return

        # Accept only forward-moving sequence numbers.
        self.last_sequence = sequence
        self.last_heartbeat_time = now

        if not self.communication_healthy:
            self.recovery_candidates += 1

            # Require multiple consecutive valid messages
            # before declaring communication healthy.
            if self.recovery_candidates >= 3:

                self.communication_healthy = True

                self.get_logger().info(
                    'Communication heartbeat recovered.'
                )

    def monitor_callback(self):

        now = time.monotonic()

        if self.last_heartbeat_time is None:
            healthy = False

        else:
            elapsed = now - self.last_heartbeat_time

            healthy = elapsed <= self.heartbeat_timeout

        if not healthy and self.communication_healthy:

            self.communication_healthy = False
            self.recovery_candidates = 0
            self.timeout_event_count += 1

            self.get_logger().warning(
                'Communication heartbeat timeout detected.'
            )

        # After timeout, allow a new publisher sequence
        # to establish a fresh baseline.
        if not healthy and self.last_heartbeat_time is not None:

            self.last_sequence = None
            self.last_heartbeat_time = None
            self.recovery_candidates = 0

        msg = Bool()
        msg.data = self.communication_healthy
        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = CommunicationMonitor()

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
