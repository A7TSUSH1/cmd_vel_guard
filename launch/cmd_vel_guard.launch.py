# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

"""Launch file for velocity_guard and status_monitor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Build the launch description for cmd_vel_guard."""
    args = [
        DeclareLaunchArgument(
            'publish_rate',
            default_value='20.0',
            description='Control loop publish rate in Hz.',
        ),
        DeclareLaunchArgument(
            'cmd_timeout',
            default_value='0.5',
            description='Timeout in seconds before stopping safely.',
        ),
        DeclareLaunchArgument(
            'max_linear_vel',
            default_value='1.0',
            description='Maximum linear velocity magnitude in m/s.',
        ),
        DeclareLaunchArgument(
            'max_angular_vel',
            default_value='1.5',
            description='Maximum angular velocity magnitude in rad/s.',
        ),
        DeclareLaunchArgument(
            'max_linear_accel',
            default_value='2.0',
            description='Maximum linear acceleration in m/s^2.',
        ),
        DeclareLaunchArgument(
            'max_angular_accel',
            default_value='3.0',
            description='Maximum angular acceleration in rad/s^2.',
        ),
        DeclareLaunchArgument(
            'use_monitor',
            default_value='true',
            description='Launch status_monitor alongside velocity_guard.',
        ),
    ]

    guard_node = Node(
        package='cmd_vel_guard',
        executable='velocity_guard',
        name='velocity_guard',
        output='screen',
        parameters=[{
            'publish_rate': ParameterValue(
                LaunchConfiguration('publish_rate'), value_type=float
            ),
            'cmd_timeout': ParameterValue(
                LaunchConfiguration('cmd_timeout'), value_type=float
            ),
            'max_linear_vel': ParameterValue(
                LaunchConfiguration('max_linear_vel'), value_type=float
            ),
            'max_angular_vel': ParameterValue(
                LaunchConfiguration('max_angular_vel'), value_type=float
            ),
            'max_linear_accel': ParameterValue(
                LaunchConfiguration('max_linear_accel'), value_type=float
            ),
            'max_angular_accel': ParameterValue(
                LaunchConfiguration('max_angular_accel'), value_type=float
            ),
        }],
    )

    monitor_node = Node(
        package='cmd_vel_guard',
        executable='status_monitor',
        name='status_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_monitor')),
    )

    return LaunchDescription(args + [guard_node, monitor_node])