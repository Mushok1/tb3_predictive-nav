#!/usr/bin/env python3
"""Map-Free Real TurtleBot3 Burger Launch (NO Premapping Required!).

Uses live online async `slam_toolbox` to map walls & boxes on the fly while our trained
Option 4 PPO policy + 20 Hz Space-Time VO safety shield navigate to any RViz 2D Goal Pose.
Works in ANY room or changing layout immediately — no saved map and no 2D Pose Estimate needed.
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
    pkg_slam = get_package_share_directory('slam_toolbox')

    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = (use_sim_time_str == 'true')
    policy_path = LaunchConfiguration('policy_path').perform(context)
    use_vo_shield = LaunchConfiguration('use_vo_shield').perform(context).strip().lower() == 'true'
    enable_camera = LaunchConfiguration('enable_camera').perform(context).strip().lower() == 'true'
    image_topic = LaunchConfiguration('image_topic').perform(context)
    detector_backend = LaunchConfiguration('detector_backend').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    max_vel_x = float(LaunchConfiguration('max_vel_x').perform(context))

    rviz_config = os.path.join(pkg_self, 'config', 'tb3_test3_rl.rviz')
    slam_params = os.path.join(pkg_self, 'config', 'slam_fast_real.yaml')
    cmd_topic = '/cmd_vel_raw' if use_vo_shield else '/cmd_vel'

    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_slam, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time_str,
                'slam_params_file': slam_params,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(rviz),
        ),
        Node(
            package='tb3_predictive_nav',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'wall_clearance_m': 0.20,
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
                'use_sim_time': use_sim_time,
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
                'use_sim_time': use_sim_time,
                'policy_path': policy_path,
                'cmd_vel_topic': cmd_topic,
                'allow_unknown': True,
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
                    'use_sim_time': use_sim_time,
                    'max_vel_x': max_vel_x,
                    'min_vel_x': -0.14,
                    'max_vel_theta': 1.5,
                    'dyn_safe_dist': 0.25,
                    'stat_safe_dist': 0.16,
                    'stat_hard_dist': 0.14,
                }],
            )
        )

    if enable_camera:
        nodes.append(
            Node(
                package='tb3_predictive_nav',
                executable='vision_obstacle_fusion',
                name='vision_obstacle_fusion',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'image_topic': image_topic,
                    'use_compressed': image_topic.endswith('/compressed'),
                    'detector_backend': detector_backend,
                }],
            )
        )

    return nodes


def generate_launch_description():
    default_policy = '/home/ayan/test3/rl_nav/models/ppo_policy.npz'
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('policy_path', default_value=default_policy),
        DeclareLaunchArgument('use_vo_shield', default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/image_raw/compressed'),
        DeclareLaunchArgument('detector_backend', default_value='auto'),
        DeclareLaunchArgument('max_vel_x', default_value='0.16'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
