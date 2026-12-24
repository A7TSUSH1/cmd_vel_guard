# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Multi-stage safety velocity filter node for cmd_vel_guard."""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def clamp(value: float, lower: float, upper: float) -> float:
    """Restrict value to the closed interval [lower, upper]."""
    return max(lower, min(value, upper))


def rate_limit(current: float, target: float, max_delta: float) -> float:
    """Move current toward target by at most max_delta."""
    if max_delta <= 0.0:
        return current
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


def is_valid_twist(msg: Twist) -> bool:
    """Return True if all Twist components are finite numbers."""
    values = (
        msg.linear.x,
        msg.linear.y,
        msg.linear.z,
        msg.angular.x,
        msg.angular.y,
        msg.angular.z,
    )
    return all(math.isfinite(v) for v in values)


class VelocityGuard(Node):
    """Filter raw velocity commands with safety limits and watchdog."""

    def __init__(self):
        """Initialize parameters, state, interfaces, and control timer."""
        super().__init__('velocity_guard')

        self.publish_rate = max(
            float(self.declare_parameter('publish_rate', 20.0).value), 1.0
        )
        self.cmd_timeout = max(
            float(self.declare_parameter('cmd_timeout', 0.5).value), 0.05
        )
        self.max_linear_vel = max(
            float(self.declare_parameter('max_linear_vel', 1.0).value), 0.0
        )
        self.max_angular_vel = max(
            float(self.declare_parameter('max_angular_vel', 1.5).value), 0.0
        )
        self.max_linear_accel = max(
            float(self.declare_parameter('max_linear_accel', 2.0).value), 0.01
        )
        self.max_angular_accel = max(
            float(self.declare_parameter('max_angular_accel', 3.0).value), 0.01
        )

        self._target_vx = 0.0
        self._target_vy = 0.0
        self._target_wz = 0.0
        self._current_vx = 0.0
        self._current_vy = 0.0
        self._current_wz = 0.0

        self._last_cmd_time = None
        self._last_update_time = self.get_clock().now()
        self._timed_out = False

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )
        self.timer = self.create_timer(
            1.0 / self.publish_rate, self.timer_callback
        )
        self.get_logger().info('velocity_guard started')

    def cmd_callback(self, msg: Twist):
        """Validate, clamp, and store the latest velocity command."""
        if not is_valid_twist(msg):
            self.get_logger().warning(
                'Received non-finite Twist; setting target to zero'
            )
            self._target_vx = 0.0
            self._target_vy = 0.0
            self._target_wz = 0.0
            return

        self._last_cmd_time = self.get_clock().now()
        self._timed_out = False
        self._target_vx = clamp(
            msg.linear.x, -self.max_linear_vel, self.max_linear_vel
        )
        self._target_vy = clamp(
            msg.linear.y, -self.max_linear_vel, self.max_linear_vel
        )
        self._target_wz = clamp(
            msg.angular.z, -self.max_angular_vel, self.max_angular_vel
        )

    def timer_callback(self):
        """Apply watchdog timeout and acceleration limits, then publish."""
        now = self.get_clock().now()
        dt = (now - self._last_update_time).nanoseconds * 1e-9
        self._last_update_time = now
        dt = clamp(dt, 0.0, 0.5)

        if self._last_cmd_time is None:
            target_vx = 0.0
            target_vy = 0.0
            target_wz = 0.0
        else:
            elapsed = (now - self._last_cmd_time).nanoseconds * 1e-9
            if elapsed > self.cmd_timeout:
                if not self._timed_out:
                    self.get_logger().warning(
                        'cmd_vel_raw timed out; stopping safely'
                    )
                    self._timed_out = True
                target_vx = 0.0
                target_vy = 0.0
                target_wz = 0.0
            else:
                target_vx = self._target_vx
                target_vy = self._target_vy
                target_wz = self._target_wz

        max_dv = self.max_linear_accel * dt
        max_dw = self.max_angular_accel * dt
        self._current_vx = rate_limit(self._current_vx, target_vx, max_dv)
        self._current_vy = rate_limit(self._current_vy, target_vy, max_dv)
        self._current_wz = rate_limit(self._current_wz, target_wz, max_dw)

        out = Twist()
        out.linear.x = self._current_vx
        out.linear.y = self._current_vy
        out.angular.z = self._current_wz
        self.pub.publish(out)


def main(args=None):
    """Entry point for the velocity_guard node."""
    rclpy.init(args=args)
    node = VelocityGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()