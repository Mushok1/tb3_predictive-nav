#!/usr/bin/env python3
"""Full predictive navigation stack + 20 Hz Space-Time VO Shield for the REAL TurtleBot3 Burger.
Runs on laptop; Pi runs `ros2 launch turtlebot3_bringup robot.launch.py` only.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    default_params = os.path.join(pkg_self, 'config', 'nav2_mppi_pred_real.yaml')
    default_map = os.path.expanduser('~/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    horizon_sec = LaunchConfiguration('horizon_sec')
    rviz = LaunchConfiguration('rviz')

    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_self, 'launch', 'nav2_predictive.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'map': map_yaml,
            'params_file': params_file,
            'rviz': rviz,
        }.items(),
    )

    detector = Node(
        package='tb3_predictive_nav',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'wall_clearance_m': 0.18,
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
            'use_sim_time': False,
            'meas_std': 0.035,
            'accel_std': 0.30,
        }],
    )

    predictor = Node(
        package='tb3_predictive_nav',
        executable='obstacle_predictor',
        name='obstacle_predictor',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'horizon_sec': ParameterValue(horizon_sec, value_type=float),
        }],
    )

    safety_filter = Node(
        package='tb3_predictive_nav',
        executable='predictive_safety_filter',
        name='predictive_safety_filter',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'max_vel_x': 0.18,
            'min_vel_x': -0.16,
            'max_vel_theta': 1.6,
            'dyn_safe_dist': 0.26,
            'stat_safe_dist': 0.19,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('horizon_sec', default_value='2.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        nav2_cmd,
        detector,
        tracker,
        predictor,
        safety_filter,
    ])
