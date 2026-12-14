#!/usr/bin/env python3
"""test3 Gazebo Simulation Launch for Option 4 Learned RL Local Planner (BC / PPO).

Launches:
  - Gazebo arena + TurtleBot3 Burger
  - Nav2 localization only (map_server + amcl)
  - Moving obstacle cylinders
  - DBSCAN detector + 2D Kalman tracker + RViz
  - Learned `rl_local_planner` (pure NumPy .npz weights, 10 Hz)
  - Optional 20 Hz Space-Time VO safety shield (`use_vo_shield:=true` or `false`)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    scenario = LaunchConfiguration('scenario').perform(context).strip().lower()
    gui = LaunchConfiguration('gui').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    num_obstacles = int(LaunchConfiguration('num_obstacles').perform(context))
    seed = int(LaunchConfiguration('seed').perform(context))
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    min_speed = float(LaunchConfiguration('min_speed').perform(context))
    max_speed = float(LaunchConfiguration('max_speed').perform(context))
    policy_path = LaunchConfiguration('policy_path').perform(context)
    use_vo_shield = LaunchConfiguration('use_vo_shield').perform(context).strip().lower() == 'true'

    if scenario == 'moving':
        world = os.path.join(pkg_self, 'worlds', 'arena_3x3_open.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'arena_3x3_open.yaml')
        include_fixed_boxes = False
    else:
        world = os.path.join(pkg_self, 'worlds', 'arena_3x3.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'arena_3x3.yaml')
        include_fixed_boxes = True
        if scenario == 'fixed':
            num_obstacles = 0

    params_file = os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml')
    rviz_config = os.path.join(pkg_self, 'config', 'tb3_predictive_nav.rviz')
    cmd_topic = '/cmd_vel_raw' if use_vo_shield else '/cmd_vel'

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_self, 'launch', 'sim_arena.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'gui': gui, 'world': world}.items(),
        ),
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'localization_launch.py')),
                    launch_arguments={
                        'map': map_yaml,
                        'use_sim_time': 'true',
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
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                    condition=IfCondition(rviz),
                ),
            ],
        ),
    ]

    if num_obstacles > 0:
        actions.append(
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='tb3_predictive_nav',
                        executable='moving_obstacles',
                        name='moving_obstacles',
                        output='screen',
                        parameters=[{
                            'use_sim_time': True,
                            'num_obstacles': num_obstacles,
                            'seed': seed,
                            'mode': mode,
                            'min_speed': min_speed,
                            'max_speed': max_speed,
                            'include_fixed_boxes': include_fixed_boxes,
                        }],
                    )
                ],
            )
        )

    rl_nodes = [
        Node(
            package='tb3_predictive_nav',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='tb3_predictive_nav',
            executable='obstacle_tracker',
            name='obstacle_tracker',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='tb3_predictive_nav',
            executable='rl_local_planner',
            name='rl_local_planner',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'policy_path': policy_path,
                'cmd_vel_topic': cmd_topic,
            }],
        ),
    ]
    if use_vo_shield:
        rl_nodes.append(
            Node(
                package='tb3_predictive_nav',
                executable='predictive_safety_filter',
                name='predictive_safety_filter',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        )
    actions.append(TimerAction(period=5.5, actions=rl_nodes))
    return actions


def generate_launch_description():
    default_policy = '/home/ayan/test3/rl_nav/models/ppo_policy.npz'
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='both',
                              description="'moving', 'both', or 'fixed'"),
        DeclareLaunchArgument('num_obstacles', default_value='3'),
        DeclareLaunchArgument('seed', default_value='404'),
        DeclareLaunchArgument('mode', default_value='patrol'),
        DeclareLaunchArgument('min_speed', default_value='0.05'),
        DeclareLaunchArgument('max_speed', default_value='0.20'),
        DeclareLaunchArgument('policy_path', default_value=default_policy),
        DeclareLaunchArgument('use_vo_shield', default_value='true',
                              description="'true' for PPO+VO Shield, 'false' for Pure PPO"),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
