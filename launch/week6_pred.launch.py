#!/usr/bin/env python3
"""Week 6 full pipeline launch (simulation):
Gazebo arena + Nav2 (MPPI + PredictedObstaclesLayer) + moving cylinders +
DBSCAN detector + Kalman tracker + 2s obstacle predictor.
"""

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
    default_params = os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml')

    scenario = LaunchConfiguration('scenario')
    num_obstacles = LaunchConfiguration('num_obstacles')
    seed = LaunchConfiguration('seed')
    mode = LaunchConfiguration('mode')
    min_speed = LaunchConfiguration('min_speed')
    max_speed = LaunchConfiguration('max_speed')
    horizon_sec = LaunchConfiguration('horizon_sec')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    params_file = LaunchConfiguration('params_file')

    sim_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'week3_sim.launch.py')
        ),
        launch_arguments={
            'scenario': scenario,
            'params_file': params_file,
            'num_obstacles': num_obstacles,
            'seed': seed,
            'mode': mode,
            'min_speed': min_speed,
            'max_speed': max_speed,
            'gui': gui,
            'rviz': rviz,
        }.items(),
    )

    detector = Node(
        package='tb3_predictive_nav',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    tracker = Node(
        package='tb3_predictive_nav',
        executable='obstacle_tracker',
        name='obstacle_tracker',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    predictor = Node(
        package='tb3_predictive_nav',
        executable='obstacle_predictor',
        name='obstacle_predictor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'horizon_sec': ParameterValue(horizon_sec, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='moving',
                              description="'moving', 'both', or 'fixed'"),
        DeclareLaunchArgument('num_obstacles', default_value='3'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='patrol'),
        DeclareLaunchArgument('min_speed', default_value='0.05'),
        DeclareLaunchArgument('max_speed', default_value='0.20'),
        DeclareLaunchArgument('horizon_sec', default_value='2.0'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        sim_nav,
        TimerAction(period=6.0, actions=[detector, tracker, predictor]),
    ])
