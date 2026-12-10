#!/usr/bin/env python3
"""Cartographer for live SLAM under Nav2 (used by slam:=true launches).

cartographer_node with the stock TurtleBot3 LDS config, plus our own non-blocking /map builder
(tb3_predictive_nav/carto_map_publisher) instead of cartographer_occupancy_grid_node.
The stock node makes blocking /submap_query calls inside its callbacks and, on the real Burger
with the full Nav2 stack, repeatedly hung forever without publishing /map (10 Dec 2026).
carto_map_publisher produces the same grid (verified cell-by-cell) but never blocks.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    carto_cfg = os.path.join(get_package_share_directory('turtlebot3_cartographer'), 'config')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', carto_cfg,
                   '-configuration_basename', 'turtlebot3_lds_2d.lua'],
    )

    map_publisher = Node(
        package='tb3_predictive_nav',
        executable='carto_map_publisher',
        name='carto_map_publisher',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[{'use_sim_time': use_sim_time,
                     'resolution': 0.05,
                     'publish_period_sec': 1.0}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        cartographer,
        map_publisher,
    ])
