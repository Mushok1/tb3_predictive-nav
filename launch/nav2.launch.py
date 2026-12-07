#!/usr/bin/env python3
"""Unified Nav2 launch for TurtleBot3 Burger (simulation or real robot on laptop)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_tb3_nav = get_package_share_directory('turtlebot3_navigation2')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    default_map = os.path.join(pkg_self, 'maps', 'arena_3x3.yaml')
    default_params = os.path.join(pkg_self, 'config', 'nav2_dwb.yaml')
    rviz_config = os.path.join(pkg_tb3_nav, 'rviz', 'tb3_navigation2.rviz')

    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true for Gazebo sim, false for real Burger'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map YAML file'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Full path to Nav2 params YAML'),
        DeclareLaunchArgument('rviz', default_value='true'),
        nav2_cmd,
        rviz_node,
    ])
