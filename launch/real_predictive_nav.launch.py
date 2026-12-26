#!/usr/bin/env python3
"""Full predictive navigation stack + 20 Hz Space-Time VO Shield for the REAL TurtleBot3 Burger.
Runs on laptop; Pi runs `ros2 launch turtlebot3_bringup robot.launch.py` only.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from tb3_predictive_nav.paths import pkg_src_dir
from tb3_predictive_nav.slam_params import make_slam_params


def generate_launch_description():
    pkg_self = get_package_share_directory('tb3_predictive_nav')
    default_params = os.path.join(pkg_self, 'config', 'nav2_mppi_pred_real.yaml')
    default_map = str(pkg_src_dir() / 'maps' / 'real_arena.yaml')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    horizon_sec = LaunchConfiguration('horizon_sec')
    rviz = LaunchConfiguration('rviz')

    def _nav2(context, *args, **kwargs):
        slam = LaunchConfiguration('slam').perform(context).strip().lower() in ('true', '1', 'yes')
        params = params_file.perform(context)
        if slam:
            params = make_slam_params(params)  # + live obstacle layer in global costmap
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_self, 'launch', 'nav2_predictive.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'map': map_yaml,
                'params_file': params,
                'rviz': rviz,
                'slam': 'true' if slam else 'false',
                'bt_xml': LaunchConfiguration('bt_xml'),
            }.items(),
        )]

    nav2_cmd = OpaqueFunction(function=_nav2)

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
            'motion_check': ParameterValue(LaunchConfiguration('motion_check'), value_type=bool),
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
            'cost_far': ParameterValue(LaunchConfiguration('pred_cost_far'), value_type=float),
            'min_predict_speed': ParameterValue(LaunchConfiguration('min_moving_speed'), value_type=float),
            'min_travel': ParameterValue(LaunchConfiguration('min_moving_travel'), value_type=float),
        }],
    )

    def shield(ctx):
        """Safety filter (+ optional residual RL layer in front of it)."""
        residual_mode = LaunchConfiguration('residual_mode').perform(ctx).strip().lower()
        residual_model = LaunchConfiguration('residual_model').perform(ctx)
        nodes = [Node(
            package='tb3_predictive_nav',
            executable='predictive_safety_filter',
            name='predictive_safety_filter',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'max_vel_x': 0.18,
                'min_vel_x': -0.16,
                'max_vel_theta': 1.6,
                'dyn_safe_dist': ParameterValue(LaunchConfiguration('dyn_safe_dist'), value_type=float),
                'stat_safe_dist': ParameterValue(LaunchConfiguration('stat_safe_dist'), value_type=float),
                'stat_hard_dist': ParameterValue(LaunchConfiguration('stat_hard_dist'), value_type=float),
                'rate_hz': ParameterValue(LaunchConfiguration('filter_rate_hz'), value_type=float),
                'min_dyn_speed': ParameterValue(LaunchConfiguration('min_moving_speed'), value_type=float),
                'min_dyn_travel': ParameterValue(LaunchConfiguration('min_moving_travel'), value_type=float),
            }],
            remappings=[] if residual_mode == 'none' else [('/cmd_vel_raw', '/cmd_vel_residual')],
        )]
        if residual_mode != 'none':
            nodes.append(Node(
                package='tb3_predictive_nav',
                executable='residual_policy',
                name='residual_policy',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'mode': residual_mode,           # off | policy (train is sim-only)
                    'model_path': residual_model,
                    # real MPPI limits (sim training used 0.22 / -0.20 / 2.2; obs scales are fixed)
                    'max_vel_x': 0.18,
                    'min_vel_x': -0.16,
                    'max_vel_theta': 1.6,
                }],
            ))
        return nodes

    safety_filter = OpaqueFunction(function=shield)

    # Wi-Fi bridge (config/robot_bridge.yaml): robot in domain 31 -> one copy per topic over Wi-Fi,
    # republished here in domain 30. Harmless if the Pi is still in domain 30 (nothing to bridge).
    bridge = ExecuteProcess(
        cmd=['ros2', 'run', 'domain_bridge', 'domain_bridge',
             os.path.join(pkg_self, 'config', 'robot_bridge.yaml')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('bridge')),
    )

    gate = Node(package='tb3_predictive_nav', executable='wait_for_robot',
                name='wait_for_robot', output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('horizon_sec', default_value='2.0'),
        DeclareLaunchArgument('pred_cost_far', default_value='130.0',
                              description='obstacle_predictor cost_far (tuned sim trial 23: 77)'),
        # Safety-filter margins, measured from the robot CENTRE (Burger radius ~0.11 m).
        # 17 Dec 2026: reduced on the user's request (were 0.26 / 0.19 / 0.15, then 0.20 / 0.16 / 0.13). LiDAR min range is 0.12 m: do not go below it.
        DeclareLaunchArgument('dyn_safe_dist', default_value='0.16',
                              description='safety filter: min distance robot centre -> moving obstacle surface [m]'),
        DeclareLaunchArgument('stat_safe_dist', default_value='0.14',
                              description='safety filter: min distance robot centre -> static LiDAR point [m]'),
        DeclareLaunchArgument('filter_rate_hz', default_value='30.0',
                              description='safety filter loop rate [Hz] (17 Dec 2026: 20 -> 30)'),
        DeclareLaunchArgument('stat_hard_dist', default_value='0.12',
                              description='safety filter: hard static limit in an emergency pinch [m]'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('bt_xml', default_value=os.path.join(pkg_self, 'config', 'navigate_to_pose_predictive.xml'),
                              description='Nav2 BT (default: replan ~0.8 Hz). navigate_to_pose_commit.xml = replan only if blocked / goal changed / every 5 s (more timeouts in sim)'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true = no preloaded map, live Cartographer SLAM'),
        DeclareLaunchArgument('residual_mode', default_value='none',
                              description="residual RL layer: 'none' (not launched), 'off' "
                                          "(pass-through test), 'policy' (trained model)"),
        DeclareLaunchArgument('residual_model', default_value='',
                              description='SAC .zip for residual_mode:=policy'),
        DeclareLaunchArgument('motion_check', default_value='true',
                              description='only objects standing where the LiDAR recently saw empty space can count '
                                          'as moving (walls / boxes never do); false = old behaviour'),
        DeclareLaunchArgument('min_moving_speed', default_value='0.08',
                              description='tracks slower than this [m/s] are static (no prediction, no '
                                          'dynamic margin); real LiDAR jitter makes boxes look 0.03-0.08 m/s'),
        DeclareLaunchArgument('min_moving_travel', default_value='0.20',
                              description='a track counts as moving only after travelling this far [m] '
                                          'from where it was first seen (table legs/boxes never do)'),
        DeclareLaunchArgument('bridge', default_value='true',
                              description='run the domain_bridge (robot must use ROS_DOMAIN_ID=31)'),
        bridge,
        # Start gate: only bring up the stack once /scan + odom TF + laser TF flow
        gate,
        RegisterEventHandler(OnProcessExit(
            target_action=gate,
            on_exit=lambda event, ctx: [nav2_cmd, detector, tracker, predictor, safety_filter]
            if event.returncode == 0 else [])),
    ])
