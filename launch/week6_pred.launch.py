#!/usr/bin/env python3
"""Week 6+ Full Predictive Stack Launch (simulation):
Gazebo arena + Nav2 (MPPI + PredictedObstaclesLayer -> /cmd_vel_raw) + moving cylinders +
DBSCAN detector + Kalman tracker + 2s obstacle predictor + 20 Hz Space-Time VO Safety Filter.
"""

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


def _setup(context, *args, **kwargs):
    pkg_self = get_package_share_directory('tb3_predictive_nav')

    scenario = LaunchConfiguration('scenario').perform(context).strip().lower()
    gui = LaunchConfiguration('gui').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    num_obstacles = int(LaunchConfiguration('num_obstacles').perform(context))
    seed = int(LaunchConfiguration('seed').perform(context))
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    min_speed = float(LaunchConfiguration('min_speed').perform(context))
    max_speed = float(LaunchConfiguration('max_speed').perform(context))
    horizon_sec = float(LaunchConfiguration('horizon_sec').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context)
    pool_size = int(LaunchConfiguration('pool_size').perform(context))
    residual_mode = LaunchConfiguration('residual_mode').perform(context).strip().lower()
    residual_model = LaunchConfiguration('residual_model').perform(context)

    x_pose = '-1.10'
    y_pose = '-1.10'
    arena_half = 1.50
    walls_only_map = os.path.join(pkg_self, 'maps', 'arena_3x3_open.yaml')

    if scenario == 'moving':
        world = os.path.join(pkg_self, 'worlds', 'arena_3x3_open.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'arena_3x3_open.yaml')
        include_fixed_boxes = False
    elif scenario == 'tight_35cm':
        world = os.path.join(pkg_self, 'worlds', 'tight_corridor_35cm.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'tight_corridor_35cm.yaml')
        include_fixed_boxes = True
        num_obstacles = 0
        pool_size = 0
        if params_file == os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml'):
            params_file = os.path.join(pkg_self, 'config', 'nav2_mppi_tight_35cm_test2.yaml')
    elif scenario == 'complex_gauntlet':
        world = os.path.join(pkg_self, 'worlds', 'complex_gauntlet.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'complex_gauntlet.yaml')
        walls_only_map = os.path.join(pkg_self, 'maps', 'complex_gauntlet_walls_only.yaml')
        include_fixed_boxes = True
        x_pose = '-2.25'
        y_pose = '-2.25'
        arena_half = 3.00
        if params_file == os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml'):
            params_file = os.path.join(pkg_self, 'config', 'nav2_mppi_complex_gauntlet.yaml')
    else:
        world = os.path.join(pkg_self, 'worlds', 'arena_3x3.world')
        map_yaml = os.path.join(pkg_self, 'maps', 'arena_3x3.yaml')
        include_fixed_boxes = True
        if scenario == 'fixed':
            num_obstacles = 0

    # Optional overrides (tuning): world file name in worlds/, map yaml path, obstacle layout preset.
    # map:=walls_only uses the open-arena map, so boxes are unknown and must be found by LiDAR.
    world_override = LaunchConfiguration('world').perform(context).strip()
    map_override = LaunchConfiguration('map').perform(context).strip()
    default_preset = 'complex_gauntlet' if scenario == 'complex_gauntlet' else 'auto'
    world_preset = LaunchConfiguration('world_preset').perform(context).strip() or default_preset
    if world_override:
        world = os.path.join(pkg_self, 'worlds', world_override)
    if map_override == 'walls_only':
        map_yaml = walls_only_map
    elif map_override:
        map_yaml = map_override

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_self, 'launch', 'sim_arena.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'gui': gui,
                'world': world,
                'x_pose': x_pose,
                'y_pose': y_pose,
            }.items(),
        ),
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_self, 'launch', 'nav2_predictive.launch.py')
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

    if num_obstacles > 0 or pool_size > 0:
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
                            'arena_half': arena_half,
                            'robot_spawn_x': float(x_pose),
                            'robot_spawn_y': float(y_pose),
                            'world_preset': world_preset,
                            'pool_size': pool_size,
                        }],
                    )
                ],
            )
        )

    perception_and_shield = [
        Node(
            package='tb3_predictive_nav',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            # params_file may carry an obstacle_detector section (e.g. wall_clearance_m)
            parameters=[params_file, {'use_sim_time': True}],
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
            executable='obstacle_predictor',
            name='obstacle_predictor',
            output='screen',
            # params_file may carry an obstacle_predictor section (tuning); launch args win
            parameters=[params_file, {
                'use_sim_time': True,
                'horizon_sec': horizon_sec,
            }],
        ),
        Node(
            package='tb3_predictive_nav',
            executable='predictive_safety_filter',
            name='predictive_safety_filter',
            output='screen',
            parameters=[params_file, {'use_sim_time': True}],
            # with the residual RL layer the shield filters the corrected command instead
            remappings=[] if residual_mode == 'none' else [('/cmd_vel_raw', '/cmd_vel_residual')],
        ),
    ]
    if residual_mode != 'none':
        perception_and_shield.append(Node(
            package='tb3_predictive_nav',
            executable='residual_policy',
            name='residual_policy',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'mode': residual_mode,          # off | train | policy
                'model_path': residual_model,
            }],
        ))
    actions.append(TimerAction(period=5.5, actions=perception_and_shield))
    return actions


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    default_params = os.path.join(pkg_self, 'config', 'nav2_mppi_pred.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='moving',
                              description="'moving', 'both', 'fixed', 'tight_35cm', or 'complex_gauntlet'"),
        DeclareLaunchArgument('num_obstacles', default_value='3'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('mode', default_value='patrol'),
        DeclareLaunchArgument('min_speed', default_value='0.05'),
        DeclareLaunchArgument('max_speed', default_value='0.20'),
        DeclareLaunchArgument('horizon_sec', default_value='2.0'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='',
                              description="override world file in worlds/ (e.g. arena_gaps.world)"),
        DeclareLaunchArgument('map', default_value='',
                              description="override map yaml; 'walls_only' = boxes unknown (LiDAR only)"),
        DeclareLaunchArgument('world_preset', default_value='',
                              description="moving-obstacle layout preset (e.g. gaps)"),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('residual_mode', default_value='none',
                              description="residual RL layer: 'none' (not launched), 'off' "
                                          "(pass-through), 'train', or 'policy'"),
        DeclareLaunchArgument('pool_size', default_value='0',
                              description='RL training: cylinders spawned once, re-laid out via /sim_obstacles/randomize'),
        DeclareLaunchArgument('residual_model', default_value='',
                              description='Stable-Baselines3 .zip for residual_mode:=policy'),
        OpaqueFunction(function=_setup),
    ])
