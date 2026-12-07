#!/usr/bin/env python3
"""Short-command Week 6 Part A launch: empty 3x3 arena + MPPI with PredictedObstaclesLayer."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_self, 'launch', 'week3_sim.launch.py')
            ),
            launch_arguments={
                'scenario': 'moving',
                'num_obstacles': '0',
                'params_file': os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml'),
                'gui': 'true',
                'rviz': 'true',
            }.items(),
        )
    ])
