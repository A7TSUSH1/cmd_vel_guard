# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Basic velocity command relay node for cmd_vel_guard."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class VelocityGuard(Node):
    """Subscribe to raw velocity commands and republish them."""

    def __init__(self):
        """Initialize the publisher and subscriber."""
        super().__init__('velocity_guard')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )
        self.get_logger().info('velocity_guard started')

    def cmd_callback(self, msg: Twist):
        """Forward received velocity command."""
        self.pub.publish(msg)


def main(args=None):
    """Entry point for the velocity_guard node."""
    rclpy.init(args=args)
    node = VelocityGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()