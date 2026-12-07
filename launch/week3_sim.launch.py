#!/usr/bin/env python3
"""All-in-one Week 3 launch: 3x3 arena + Nav2 MPPI + seeded moving cylinders."""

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

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    num_obstacles = LaunchConfiguration('num_obstacles')
    seed = LaunchConfiguration('seed')
    mode = LaunchConfiguration('mode')
    min_speed = LaunchConfiguration('min_speed')
    max_speed = LaunchConfiguration('max_speed')
    include_fixed_boxes = LaunchConfiguration('include_fixed_boxes')

    default_world = os.path.join(pkg_self, 'worlds', 'arena_3x3.world')
    default_map = os.path.join(pkg_self, 'maps', 'arena_3x3.yaml')
    default_params = os.path.join(pkg_self, 'config', 'nav2_mppi.yaml')

    sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'sim_arena.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'gui': gui,
            'world': world,
        }.items(),
    )

    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'nav2.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'map': map_yaml,
            'params_file': params_file,
            'rviz': rviz,
        }.items(),
    )

    moving_obstacles_node = Node(
        package='tb3_predictive_nav',
        executable='moving_obstacles',
        name='moving_obstacles',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'num_obstacles': ParameterValue(num_obstacles, value_type=int),
            'seed': ParameterValue(seed, value_type=int),
            'mode': mode,
            'min_speed': ParameterValue(min_speed, value_type=float),
            'max_speed': ParameterValue(max_speed, value_type=float),
            'include_fixed_boxes': ParameterValue(include_fixed_boxes, value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('num_obstacles', default_value='4',
                              description='Number of moving cylinders (3 to 6; fallback <= 3)'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='bounce',
                              description="'bounce' (default) or 'patrol' (Week 3 fallback)"),
        DeclareLaunchArgument('min_speed', default_value='0.05'),
        DeclareLaunchArgument('max_speed', default_value='0.20'),
        DeclareLaunchArgument('include_fixed_boxes', default_value='true'),
        sim_cmd,
        # Delay Nav2 and obstacle spawner slightly so Gazebo services are up
        TimerAction(period=3.0, actions=[nav2_cmd]),
        TimerAction(period=5.0, actions=[moving_obstacles_node]),
    ])
