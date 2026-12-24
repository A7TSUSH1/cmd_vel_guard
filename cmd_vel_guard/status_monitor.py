# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Status monitoring node that logs velocity_guard state transitions."""

from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def extract_kv(msg: DiagnosticStatus) -> dict[str, str]:
    """Convert DiagnosticStatus KeyValue entries to a dictionary."""
    return {kv.key: kv.value for kv in msg.values}


def format_status(msg: DiagnosticStatus) -> tuple[str, str]:
    """Return (state, formatted_line) from a DiagnosticStatus message."""
    values = extract_kv(msg)
    state = values.get('state', 'UNKNOWN')
    vx = values.get('current_vx', '?')
    vy = values.get('current_vy', '?')
    wz = values.get('current_wz', '?')
    line = (
        f'State: {state} | {msg.message} '
        f'(vx={vx}, vy={vy}, wz={wz})'
    )
    return state, line


class StatusMonitor(Node):
    """Subscribe to velocity_guard/status and report state changes."""

    def __init__(self):
        """Initialize parameter, state tracking, and subscriber."""
        super().__init__('status_monitor')
        self.log_all = bool(self.declare_parameter('log_all', False).value)
        self._last_signature = None
        self.sub = self.create_subscription(
            DiagnosticStatus,
            'velocity_guard/status',
            self.status_callback,
            10,
        )
        self.get_logger().info('status_monitor started')

    def status_callback(self, msg: DiagnosticStatus):
        """Log guard status when state changes or when log_all is enabled."""
        state, line = format_status(msg)
        signature = (msg.level, state, msg.message)
        if not self.log_all and signature == self._last_signature:
            return
        self._last_signature = signature

        if msg.level == DiagnosticStatus.ERROR:
            self.get_logger().error(line)
        elif msg.level == DiagnosticStatus.WARN:
            self.get_logger().warning(line)
        else:
            self.get_logger().info(line)


def main(args=None):
    """Run the status_monitor node."""
    rclpy.init(args=args)
    node = StatusMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()