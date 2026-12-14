#!/usr/bin/env python3
"""Short-command real-robot Nav2 launch (DWB or reactive MPPI; Pi runs bringup only).

slam:=false (default): saved map + AMCL (Week 2/7 fixed-map experiments).
slam:=true           : NO preloaded map. Cartographer builds the map live while Nav2 drives
                       (changing-environment tests). Start the robot where you want map (0, 0).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tb3_predictive_nav.paths import pkg_src_dir
from tb3_predictive_nav.slam_params import make_slam_params


def _setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    map_yaml = LaunchConfiguration('map').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    slam = LaunchConfiguration('slam').perform(context).strip().lower() in ('true', '1', 'yes')

    if controller == 'dwb_slow':
        params = os.path.join(pkg_self, 'config', 'nav2_dwb_slow.yaml')
    elif controller == 'dwb':
        params = os.path.join(pkg_self, 'config', 'nav2_dwb.yaml')
    else:
        params = os.path.join(pkg_self, 'config', 'nav2_mppi_real.yaml')

    if not slam:
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_self, 'launch', 'nav2.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'map': map_yaml,
                    'params_file': params,
                    'rviz': rviz,
                }.items(),
            )
        ]

    # --- SLAM mode: Cartographer (map + map->odom TF) + Nav2 navigation servers only ---
    slam_params = make_slam_params(params)
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_self, 'launch', 'cartographer_slam.launch.py')
            ),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': slam_params,
                'autostart': 'true',
            }.items(),
        ),
    ]
    if rviz.lower() == 'true':
        # Start RViz only once Cartographer's map frame exists; otherwise RViz can stay stuck
        # on "Frame [map] does not exist" and show nothing.
        actions.append(TimerAction(period=12.0, actions=[Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(pkg_self, 'config', 'tb3_predictive_nav.rviz')],
            parameters=[{'use_sim_time': False}],
            output='screen',
        )]))
    return actions


def generate_launch_description():
    gate = Node(package='tb3_predictive_nav', executable='wait_for_robot',
                name='wait_for_robot', output='screen')
    default_map = str(pkg_src_dir() / 'maps' / 'real_arena.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='mppi',
                              description="'dwb', 'dwb_slow' (0.15 m/s fallback), or 'mppi'"),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true = no preloaded map, live Cartographer SLAM'),
        # Start gate: only bring up Cartographer/Nav2 once /scan + odom TF + laser TF flow
        gate,
        RegisterEventHandler(OnProcessExit(
            target_action=gate,
            on_exit=lambda event, ctx: [OpaqueFunction(function=_setup)]
            if event.returncode == 0 else [])),
    ])
