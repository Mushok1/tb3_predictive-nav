#!/usr/bin/env python3
"""test3 Real TurtleBot3 Burger Hardware Launch for Option 4 Trained PPO Policy + 20 Hz VO Shield.

Runs on the LAPTOP (Pi runs `ros2 launch turtlebot3_bringup robot.launch.py` only).
Conservative real-robot limits: v in [-0.14, 0.16] m/s, w in [-1.5, 1.5] rad/s, VO Shield ON.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map').perform(context)
    policy_path = LaunchConfiguration('policy_path').perform(context)
    use_vo_shield = LaunchConfiguration('use_vo_shield').perform(context).strip().lower() == 'true'
    rviz = LaunchConfiguration('rviz').perform(context)
    max_vel_x = float(LaunchConfiguration('max_vel_x').perform(context))

    params_file = os.path.join(pkg_self, 'config', 'nav2_mppi_pred_real.yaml')
    rviz_config = os.path.join(pkg_self, 'config', 'tb3_predictive_nav.rviz')
    cmd_topic = '/cmd_vel_raw' if use_vo_shield else '/cmd_vel'

    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'localization_launch.py')),
            launch_arguments={
                'map': map_yaml,
                'use_sim_time': 'false',
                'autostart': 'true',
                'params_file': params_file,
                'use_composition': 'False',
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': False}],
            output='screen',
            condition=IfCondition(rviz),
        ),
        Node(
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
        ),
        Node(
            package='tb3_predictive_nav',
            executable='obstacle_tracker',
            name='obstacle_tracker',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'meas_std': 0.035,
                'accel_std': 0.30,
            }],
        ),
        Node(
            package='tb3_predictive_nav',
            executable='rl_local_planner',
            name='rl_local_planner',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'policy_path': policy_path,
                'cmd_vel_topic': cmd_topic,
                'max_vel_x': max_vel_x,
                'min_vel_x': -0.14,
                'max_vel_theta': 1.5,
                'xy_goal_tolerance': 0.20,
            }],
        ),
    ]

    if use_vo_shield:
        nodes.append(
            Node(
                package='tb3_predictive_nav',
                executable='predictive_safety_filter',
                name='predictive_safety_filter',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'max_vel_x': max_vel_x,
                    'min_vel_x': -0.14,
                    'max_vel_theta': 1.5,
                    'dyn_safe_dist': 0.26,
                    'stat_safe_dist': 0.19,
                    'stat_hard_dist': 0.16,
                }],
            )
        )

    return nodes


def generate_launch_description():
    default_map = '/home/ayan/test3/maps/real_arena.yaml'
    default_policy = '/home/ayan/test3/rl_nav/models/ppo_policy.npz'
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('policy_path', default_value=default_policy),
        DeclareLaunchArgument('use_vo_shield', default_value='true'),
        DeclareLaunchArgument('max_vel_x', default_value='0.16'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
