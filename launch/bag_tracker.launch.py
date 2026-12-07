#!/usr/bin/env python3
"""Run DBSCAN detector + Kalman tracker on a recorded real-robot ros2 bag at home.

Usage:
  Terminal 1: ros2 launch tb3_predictive_nav bag_tracker.launch.py
  Terminal 2: ros2 bag play ~/turtlebot3_ws/src/tb3_predictive_nav/bags/<bag_folder> --clock --loop
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_tb3_nav = get_package_share_directory('turtlebot3_navigation2')
    rviz_config = os.path.join(pkg_tb3_nav, 'rviz', 'tb3_navigation2.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_static_map = LaunchConfiguration('use_static_map')
    max_scan_range = LaunchConfiguration('max_scan_range')
    rviz = LaunchConfiguration('rviz')

    detector = Node(
        package='tb3_predictive_nav',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'use_static_map': ParameterValue(use_static_map, value_type=bool),
            'max_scan_range': ParameterValue(max_scan_range, value_type=float),
            'dbscan_eps': 0.22,
            'dbscan_min_samples': 3,
        }],
    )

    tracker = Node(
        package='tb3_predictive_nav',
        executable='obstacle_tracker',
        name='obstacle_tracker',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'meas_std': 0.035,
            'accel_std': 0.30,
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        output='screen',
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Match ros2 bag play --clock'),
        DeclareLaunchArgument('use_static_map', default_value='false',
                              description='false when replaying raw bag without map_server'),
        DeclareLaunchArgument('max_scan_range', default_value='2.5',
                              description='Crop distant room walls if no static map is loaded'),
        DeclareLaunchArgument('rviz', default_value='true'),
        detector,
        tracker,
        rviz_node,
    ])
