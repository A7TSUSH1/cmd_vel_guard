# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Unit tests for pure helper functions in cmd_vel_guard."""

import math
import unittest

from cmd_vel_guard.status_monitor import extract_kv, format_status
from cmd_vel_guard.velocity_guard import (
    clamp,
    is_valid_twist,
    rate_limit,
    validate_parameter,
)
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist


class TestVelocityGuardHelpers(unittest.TestCase):
    """Test math and validation helpers in velocity_guard."""

    def test_clamp(self):
        """Clamp keeps values within [lower, upper]."""
        self.assertAlmostEqual(clamp(0.5, -1.0, 1.0), 0.5)
        self.assertAlmostEqual(clamp(3.0, -1.0, 1.0), 1.0)
        self.assertAlmostEqual(clamp(-3.0, -1.0, 1.0), -1.0)
        self.assertAlmostEqual(clamp(0.5, 0.0, 0.0), 0.0)

    def test_rate_limit(self):
        """Rate limit bounds step size and preserves sign."""
        self.assertAlmostEqual(rate_limit(0.0, 1.0, 0.1), 0.1)
        self.assertAlmostEqual(rate_limit(0.95, 1.0, 0.1), 1.0)
        self.assertAlmostEqual(rate_limit(1.0, 0.0, 0.2), 0.8)
        self.assertAlmostEqual(rate_limit(0.1, 0.0, 0.2), 0.0)
        self.assertAlmostEqual(rate_limit(0.5, 1.0, 0.0), 0.5)
        self.assertAlmostEqual(rate_limit(0.5, 1.0, -0.1), 0.5)

    def test_is_valid_twist(self):
        """Non-finite Twist fields are rejected."""
        msg = Twist()
        msg.linear.x = 0.5
        msg.angular.z = -0.3
        self.assertTrue(is_valid_twist(msg))

        for bad in (math.nan, math.inf, -math.inf):
            bad_lin = Twist()
            bad_lin.linear.x = bad
            self.assertFalse(is_valid_twist(bad_lin))

            bad_ang = Twist()
            bad_ang.angular.z = bad
            self.assertFalse(is_valid_twist(bad_ang))

    def test_validate_parameter(self):
        """Parameter validation accepts valid numbers and rejects bad ones."""
        self.assertEqual(
            validate_parameter('max_linear_vel', 0.5), (True, 0.5, '')
        )
        self.assertEqual(
            validate_parameter('publish_rate', 20), (True, 20.0, '')
        )
        self.assertEqual(
            validate_parameter('unknown_param', 1.0), (True, None, '')
        )
        self.assertFalse(validate_parameter('max_linear_vel', -0.1)[0])
        self.assertFalse(validate_parameter('max_angular_vel', -1.0)[0])
        self.assertFalse(validate_parameter('max_linear_accel', 0.0)[0])
        self.assertFalse(validate_parameter('max_angular_accel', 0.005)[0])
        self.assertFalse(validate_parameter('cmd_timeout', 0.01)[0])
        self.assertFalse(validate_parameter('publish_rate', 0.5)[0])
        self.assertFalse(validate_parameter('publish_rate', 250.0)[0])
        self.assertFalse(validate_parameter('max_linear_vel', True)[0])
        self.assertFalse(validate_parameter('max_linear_vel', 'fast')[0])
        self.assertFalse(validate_parameter('max_linear_vel', math.nan)[0])
        self.assertFalse(validate_parameter('max_linear_vel', math.inf)[0])


class TestStatusMonitorHelpers(unittest.TestCase):
    """Test formatting helpers in status_monitor."""

    def test_extract_kv_and_format_status(self):
        """Format status extracts state and current velocity fields."""
        msg = DiagnosticStatus()
        msg.message = 'Velocity command clamped'
        msg.values = [
            KeyValue(key='state', value='CLAMPED'),
            KeyValue(key='current_vx', value='0.600'),
            KeyValue(key='current_vy', value='0.000'),
            KeyValue(key='current_wz', value='0.100'),
        ]
        kv = extract_kv(msg)
        self.assertEqual(kv['state'], 'CLAMPED')

        state, line = format_status(msg)
        self.assertEqual(state, 'CLAMPED')
        self.assertIn('State: CLAMPED', line)
        self.assertIn('Velocity command clamped', line)
        self.assertIn('vx=0.600', line)
        self.assertIn('wz=0.100', line)

    def test_format_status_missing_fields(self):
        """Missing KeyValue fields fall back cleanly."""
        msg = DiagnosticStatus()
        msg.message = 'Empty'
        state, line = format_status(msg)
        self.assertEqual(state, 'UNKNOWN')
        self.assertIn('vx=?', line)


if __name__ == '__main__':
    unittest.main()