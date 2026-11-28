#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt32


class GroundStationHeartbeat(Node):

    def __init__(self):
        super().__init__('ground_station_heartbeat')

        self.sequence_number = 0

        self.publisher = self.create_publisher(
            UInt32,
            '/drone/communication/heartbeat',
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.publish_heartbeat
        )

        self.get_logger().info(
            'Ground station heartbeat publisher started.'
        )

    def publish_heartbeat(self):

        msg = UInt32()
        msg.data = self.sequence_number

        self.publisher.publish(msg)

        self.sequence_number = (self.sequence_number + 1) % (2**32)


def main(args=None):

    rclpy.init(args=args)

    node = GroundStationHeartbeat()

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
