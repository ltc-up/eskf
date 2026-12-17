#!/usr/bin/env python3
"""Test-only byte-preserving ROS relay for the SIM-0 VectorNav CommonGroup."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vectornav_msgs.msg import CommonGroup


class Sim0CommonRelay(Node):
    def __init__(self):
        super().__init__('sim0_common_relay')
        self.count = 0
        self.pub = self.create_publisher(CommonGroup, '/vectornav/raw/common',
                                         qos_profile_sensor_data)
        self.sub = self.create_subscription(CommonGroup, '/flyeagle/vectornav/raw/common',
                                            self.callback, qos_profile_sensor_data)
        self.get_logger().info('relay ready: /flyeagle/vectornav/raw/common -> /vectornav/raw/common')

    def callback(self, msg):
        self.pub.publish(msg)
        self.count += 1
        if self.count == 1 or self.count % 100 == 0:
            self.get_logger().info(f'relayed CommonGroup messages={self.count}')


def main():
    rclpy.init()
    node = Sim0CommonRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
