#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class CommunicationStatus(Node):

    def __init__(self):
        super().__init__('communication_status')

        self.declare_parameter('connected', True)

        self.publisher = self.create_publisher(
            Bool,
            '/drone/sensors/communication/connected',
            10
        )

        self.timer = self.create_timer(0.1, self.publish_status)

    def publish_status(self):
        connected = self.get_parameter('connected').get_parameter_value().bool_value

        msg = Bool()
        msg.data = connected

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = CommunicationStatus()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
