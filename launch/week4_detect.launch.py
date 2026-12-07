#!/usr/bin/env python3
"""Week 4 launch: 3x3 arena + Nav2 + moving cylinder(s) + DBSCAN obstacle detector."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')

    scenario = LaunchConfiguration('scenario')
    num_obstacles = LaunchConfiguration('num_obstacles')
    seed = LaunchConfiguration('seed')
    mode = LaunchConfiguration('mode')
    method = LaunchConfiguration('method')
    dbscan_eps = LaunchConfiguration('dbscan_eps')
    dbscan_min_samples = LaunchConfiguration('dbscan_min_samples')
    wall_clearance_m = LaunchConfiguration('wall_clearance_m')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    sim_and_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'week3_sim.launch.py')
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

    detector_node = Node(
        package='tb3_predictive_nav',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'method': method,
            'dbscan_eps': ParameterValue(dbscan_eps, value_type=float),
            'dbscan_min_samples': ParameterValue(dbscan_min_samples, value_type=int),
            'wall_clearance_m': ParameterValue(wall_clearance_m, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='both',
                              description="'both' (fixed boxes + moving cylinder) or 'moving'"),
        DeclareLaunchArgument('num_obstacles', default_value='1',
                              description='Start with 1 cylinder for Week 4 Gate, then test 3-4'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='patrol'),
        DeclareLaunchArgument('method', default_value='dbscan',
                              description="'dbscan' (default) or 'threshold' (Week 4 fallback)"),
        DeclareLaunchArgument('dbscan_eps', default_value='0.20'),
        DeclareLaunchArgument('dbscan_min_samples', default_value='3'),
        DeclareLaunchArgument('wall_clearance_m', default_value='0.16'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        sim_and_nav,
        TimerAction(period=6.0, actions=[detector_node]),
    ])
