# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Multi-stage safety velocity filter node for cmd_vel_guard."""

import math

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import SetBool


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


def validate_parameter(name: str, value) -> tuple[bool, float | None, str]:
    """Validate a numeric guard parameter."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False, None, f'{name} must be a number'
    num = float(value)
    if not math.isfinite(num):
        return False, None, f'{name} must be finite'

    rules = {
        'publish_rate': (1.0, 200.0, 'publish_rate must be in [1.0, 200.0]'),
        'cmd_timeout': (0.05, math.inf, 'cmd_timeout must be >= 0.05'),
        'max_linear_vel': (0.0, math.inf, 'max_linear_vel must be >= 0.0'),
        'max_angular_vel': (0.0, math.inf, 'max_angular_vel must be >= 0.0'),
        'max_linear_accel': (
            0.01,
            math.inf,
            'max_linear_accel must be >= 0.01',
        ),
        'max_angular_accel': (
            0.01,
            math.inf,
            'max_angular_accel must be >= 0.01',
        ),
    }
    if name not in rules:
        return True, None, ''
    low, high, msg = rules[name]
    if num < low or num > high:
        return False, None, msg
    return True, num, ''


class VelocityGuard(Node):
    """Filter raw velocity commands with safety limits and watchdog."""

    def __init__(self):
        """Initialize parameters, state, interfaces, and control timer."""
        super().__init__('velocity_guard')

        defaults = {
            'publish_rate': 20.0,
            'cmd_timeout': 0.5,
            'max_linear_vel': 1.0,
            'max_angular_vel': 1.5,
            'max_linear_accel': 2.0,
            'max_angular_accel': 3.0,
        }
        loaded = {}
        for name, default_value in defaults.items():
            raw = self.declare_parameter(name, default_value).value
            ok, val, reason = validate_parameter(name, raw)
            if not ok:
                raise ValueError(f'Invalid parameter {name}: {reason}')
            loaded[name] = val

        self.publish_rate = loaded['publish_rate']
        self.cmd_timeout = loaded['cmd_timeout']
        self.max_linear_vel = loaded['max_linear_vel']
        self.max_angular_vel = loaded['max_angular_vel']
        self.max_linear_accel = loaded['max_linear_accel']
        self.max_angular_accel = loaded['max_angular_accel']

        self._target_vx = 0.0
        self._target_vy = 0.0
        self._target_wz = 0.0
        self._current_vx = 0.0
        self._current_vy = 0.0
        self._current_wz = 0.0

        self._estop = False
        self._timed_out = False
        self._invalid_cmd = False
        self._clamped = False
        self._last_cmd_time = None
        self._last_update_time = self.get_clock().now()

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(
            DiagnosticStatus, 'velocity_guard/status', 10
        )
        self.sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )
        self.estop_srv = self.create_service(
            SetBool, 'emergency_stop', self.estop_callback
        )
        self.add_on_set_parameters_callback(self.parameter_callback)
        self.timer = self.create_timer(
            1.0 / self.publish_rate, self.timer_callback
        )
        self.get_logger().info('velocity_guard started')

    def parameter_callback(self, params):
        """Validate and apply dynamic parameter updates atomically."""
        updates = {}
        for param in params:
            ok, val, reason = validate_parameter(param.name, param.value)
            if not ok:
                self.get_logger().warning(f'Rejected parameter: {reason}')
                return SetParametersResult(successful=False, reason=reason)
            if val is not None:
                updates[param.name] = val

        for name, val in updates.items():
            if name == 'publish_rate':
                if val != self.publish_rate:
                    self.publish_rate = val
                    self.timer.cancel()
                    self.destroy_timer(self.timer)
                    self.timer = self.create_timer(
                        1.0 / self.publish_rate, self.timer_callback
                    )
            else:
                setattr(self, name, val)

        new_vx = clamp(
            self._target_vx, -self.max_linear_vel, self.max_linear_vel
        )
        new_vy = clamp(
            self._target_vy, -self.max_linear_vel, self.max_linear_vel
        )
        new_wz = clamp(
            self._target_wz, -self.max_angular_vel, self.max_angular_vel
        )
        if (
            new_vx != self._target_vx
            or new_vy != self._target_vy
            or new_wz != self._target_wz
        ):
            self._clamped = True
        self._target_vx = new_vx
        self._target_vy = new_vy
        self._target_wz = new_wz
        return SetParametersResult(successful=True)

    def estop_callback(self, request: SetBool.Request, response):
        """Engage or release emergency stop via service call."""
        if request.data:
            self._estop = True
            self._target_vx = 0.0
            self._target_vy = 0.0
            self._target_wz = 0.0
            self._current_vx = 0.0
            self._current_vy = 0.0
            self._current_wz = 0.0
            self._clamped = False
            self.pub.publish(Twist())
            self.get_logger().warning('Emergency stop engaged')
            response.success = True
            response.message = 'Emergency stop engaged'
        else:
            self._estop = False
            self._target_vx = 0.0
            self._target_vy = 0.0
            self._target_wz = 0.0
            self._clamped = False
            self._last_cmd_time = None
            self._timed_out = False
            self._invalid_cmd = False
            self.get_logger().info('Emergency stop released')
            response.success = True
            response.message = 'Emergency stop released'
        return response

    def cmd_callback(self, msg: Twist):
        """Validate, clamp, and store the latest velocity command."""
        if self._estop:
            return

        if not is_valid_twist(msg):
            self.get_logger().warning(
                'Received non-finite Twist; setting target to zero'
            )
            self._invalid_cmd = True
            self._clamped = False
            self._target_vx = 0.0
            self._target_vy = 0.0
            self._target_wz = 0.0
            return

        clamped_vx = clamp(
            msg.linear.x, -self.max_linear_vel, self.max_linear_vel
        )
        clamped_vy = clamp(
            msg.linear.y, -self.max_linear_vel, self.max_linear_vel
        )
        clamped_wz = clamp(
            msg.angular.z, -self.max_angular_vel, self.max_angular_vel
        )
        self._last_cmd_time = self.get_clock().now()
        self._timed_out = False
        self._invalid_cmd = False
        self._clamped = (
            clamped_vx != msg.linear.x
            or clamped_vy != msg.linear.y
            or clamped_wz != msg.angular.z
        )
        self._target_vx = clamped_vx
        self._target_vy = clamped_vy
        self._target_wz = clamped_wz

    def _build_status(self) -> DiagnosticStatus:
        """Create DiagnosticStatus representing current guard state."""
        status = DiagnosticStatus()
        status.name = self.get_name()
        status.hardware_id = 'cmd_vel_guard'

        if self._estop:
            status.level = DiagnosticStatus.ERROR
            status.message = 'Emergency stop engaged'
            state = 'ESTOP'
        elif self._invalid_cmd:
            status.level = DiagnosticStatus.WARN
            status.message = 'Non-finite command rejected'
            state = 'INVALID_CMD'
        elif self._timed_out:
            status.level = DiagnosticStatus.WARN
            status.message = 'Command timeout; stopping safely'
            state = 'TIMEOUT'
        elif self._last_cmd_time is None:
            status.level = DiagnosticStatus.OK
            status.message = 'Waiting for velocity command'
            state = 'IDLE'
        elif self._clamped:
            status.level = DiagnosticStatus.WARN
            status.message = 'Velocity command clamped'
            state = 'CLAMPED'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'Active'
            state = 'ACTIVE'

        status.values = [
            KeyValue(key='state', value=state),
            KeyValue(key='estop', value=str(self._estop).lower()),
            KeyValue(key='timed_out', value=str(self._timed_out).lower()),
            KeyValue(key='clamped', value=str(self._clamped).lower()),
            KeyValue(key='invalid_cmd', value=str(self._invalid_cmd).lower()),
            KeyValue(key='target_vx', value=f'{self._target_vx:.3f}'),
            KeyValue(key='current_vx', value=f'{self._current_vx:.3f}'),
            KeyValue(key='target_vy', value=f'{self._target_vy:.3f}'),
            KeyValue(key='current_vy', value=f'{self._current_vy:.3f}'),
            KeyValue(key='target_wz', value=f'{self._target_wz:.3f}'),
            KeyValue(key='current_wz', value=f'{self._current_wz:.3f}'),
        ]
        return status

    def timer_callback(self):
        """Apply E-stop, watchdog timeout, and acceleration limits."""
        now = self.get_clock().now()
        dt = (now - self._last_update_time).nanoseconds * 1e-9
        self._last_update_time = now
        dt = clamp(dt, 0.0, 0.5)

        if self._estop:
            self._current_vx = 0.0
            self._current_vy = 0.0
            self._current_wz = 0.0
        else:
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
                        self._clamped = False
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
        self.status_pub.publish(self._build_status())


def main(args=None):
    """Run the velocity_guard node."""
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