#!/usr/bin/env python3
"""Short-command real-robot Nav2 launch (DWB or reactive MPPI; Pi runs bringup only)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    map_yaml = LaunchConfiguration('map').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)

    if controller == 'dwb_slow':
        params = os.path.join(pkg_self, 'config', 'nav2_dwb_slow.yaml')
    elif controller == 'dwb':
        params = os.path.join(pkg_self, 'config', 'nav2_dwb.yaml')
    else:
        params = os.path.join(pkg_self, 'config', 'nav2_mppi_real.yaml')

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


def generate_launch_description():
    default_map = os.path.expanduser('~/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='mppi',
                              description="'dwb', 'dwb_slow' (0.15 m/s fallback), or 'mppi'"),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
