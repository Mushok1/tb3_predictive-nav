#!/usr/bin/env python3
"""Week 5 launch: 3x3 arena + Nav2 + moving cylinder(s) + DBSCAN detector + Kalman tracker."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')

    scenario = LaunchConfiguration('scenario')
    num_obstacles = LaunchConfiguration('num_obstacles')
    seed = LaunchConfiguration('seed')
    mode = LaunchConfiguration('mode')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    detect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'week4_detect.launch.py')
        ),
        launch_arguments={
            'scenario': scenario,
            'num_obstacles': num_obstacles,
            'seed': seed,
            'mode': mode,
            'gui': gui,
            'rviz': rviz,
        }.items(),
    )

    tracker_node = Node(
        package='tb3_predictive_nav',
        executable='obstacle_tracker',
        name='obstacle_tracker',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='both',
                              description="'both' (fixed boxes + moving) or 'moving'"),
        DeclareLaunchArgument('num_obstacles', default_value='3'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='patrol'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        detect_launch,
        TimerAction(period=6.5, actions=[tracker_node]),
    ])
