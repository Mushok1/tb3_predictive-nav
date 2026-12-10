#!/usr/bin/env python3
"""Xbox One controller teleop tuned for TurtleBot3 Burger (hold LB to drive, RB for turbo)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    default_cfg = os.path.join(pkg_self, 'config', 'xbox_burger.yaml')

    joy_dev = LaunchConfiguration('joy_dev')
    cmd_vel_topic = LaunchConfiguration('cmd_vel')

    return LaunchDescription([
        DeclareLaunchArgument('joy_dev', default_value='0'),
        DeclareLaunchArgument('cmd_vel', default_value='/cmd_vel'),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'device_id': ParameterValue(joy_dev, value_type=int),
                'deadzone': 0.12,
                'autorepeat_rate': 20.0,
            }],
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            output='screen',
            parameters=[default_cfg],
            remappings=[('/cmd_vel', cmd_vel_topic)],
        ),
        # Emergency stop: B = stop + cancel Nav2 goals, START = release, auto-stop if controller drops
        Node(
            package='tb3_predictive_nav',
            executable='estop',
            name='estop',
            output='screen',
            parameters=[{'cmd_vel': cmd_vel_topic}],
        ),
    ])
