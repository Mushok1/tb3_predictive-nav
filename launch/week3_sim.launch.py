#!/usr/bin/env python3
"""All-in-one Week 3 launch: 3x3 arena + Nav2 (MPPI or DWB) + seeded moving cylinders."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tb3_predictive_nav.paths import pkg_src_dir


def _pkg_asset(pkg_share: str, *rel_parts: str) -> str:
    installed = os.path.join(pkg_share, *rel_parts)
    if os.path.exists(installed):
        return installed
    return str(pkg_src_dir().joinpath(*rel_parts))


def _launch_setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')

    scenario = LaunchConfiguration('scenario').perform(context).strip().lower()
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    gui = LaunchConfiguration('gui').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    num_obstacles = int(LaunchConfiguration('num_obstacles').perform(context))
    seed = int(LaunchConfiguration('seed').perform(context))
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    min_speed = float(LaunchConfiguration('min_speed').perform(context))
    max_speed = float(LaunchConfiguration('max_speed').perform(context))

    if scenario == 'moving':
        world = _pkg_asset(pkg_self, 'worlds', 'arena_3x3_open.world')
        map_yaml = _pkg_asset(pkg_self, 'maps', 'arena_3x3_open.yaml')
        include_fixed_boxes = False
    elif scenario == 'static_maze':
        world = _pkg_asset(pkg_self, 'worlds', 'static_maze.world')
        map_yaml = _pkg_asset(pkg_self, 'maps', 'static_maze.yaml')
        include_fixed_boxes = True
        num_obstacles = 0
    elif scenario == 'maze_10x10':
        world = _pkg_asset(pkg_self, 'worlds', 'maze_10x10.world')
        map_yaml = _pkg_asset(pkg_self, 'maps', 'maze_10x10.yaml')
        include_fixed_boxes = True
        num_obstacles = 0
    else:
        # 'both' (fixed + moving) or 'fixed'
        world = _pkg_asset(pkg_self, 'worlds', 'arena_3x3.world')
        map_yaml = _pkg_asset(pkg_self, 'maps', 'arena_3x3.yaml')
        include_fixed_boxes = True
        if scenario == 'fixed':
            num_obstacles = 0

    params_override = LaunchConfiguration('params_file').perform(context).strip()
    if params_override:
        params_file = params_override
    elif controller == 'dwb':
        params_file = os.path.join(pkg_self, 'config', 'nav2_dwb.yaml')
    elif scenario == 'maze_10x10':
        params_file = _pkg_asset(pkg_self, 'config', 'nav2_mppi_maze_10x10.yaml')
    else:
        params_file = os.path.join(pkg_self, 'config', 'nav2_mppi.yaml')

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_self, 'launch', 'sim_arena.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'gui': gui,
                'world': world,
            }.items(),
        ),
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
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

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='moving',
                              description="'moving' (open 3x3 + cylinders), 'both' (fixed boxes + cylinders), 'fixed', 'static_maze', or 'maze_10x10'"),
        DeclareLaunchArgument('controller', default_value='mppi',
                              description="'mppi' or 'dwb'"),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Optional explicit Nav2 YAML path overriding controller arg'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('num_obstacles', default_value='4',
                              description='Number of moving cylinders (3 to 6; fallback <= 3)'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='bounce',
                              description="'bounce' (default) or 'patrol' (Week 3 fallback)"),
        DeclareLaunchArgument('min_speed', default_value='0.05'),
        DeclareLaunchArgument('max_speed', default_value='0.20'),
        OpaqueFunction(function=_launch_setup),
    ])
