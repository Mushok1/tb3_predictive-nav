#!/usr/bin/env python3
"""Standalone Camera V2 + 2D LiDAR Fusion & Semantic Tracking Launch (Stage 2 + Stage 3).

Run on the LAPTOP while Pi streams `/image_raw/compressed` (or `/image_raw`), `/scan`, and `/odom`.
View the annotated live camera feed in `rqt_image_view` -> `/vision_obstacles/image_annotated/compressed`.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/image_raw/compressed'),
        DeclareLaunchArgument('use_compressed', default_value='true'),
        DeclareLaunchArgument('detector_backend', default_value='auto',
                              description="'auto', 'yolo', 'onnx', 'hog', or 'none'"),
        DeclareLaunchArgument('yolo_model', default_value='yolov8n.pt'),
        DeclareLaunchArgument('onnx_model', default_value=''),
        DeclareLaunchArgument('cam_height_m', default_value='0.115'),
        DeclareLaunchArgument('cam_x_m', default_value='0.065'),
        DeclareLaunchArgument('cam_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('enable_low_obstacles', default_value='true'),
        Node(
            package='tb3_predictive_nav',
            executable='vision_obstacle_fusion',
            name='vision_obstacle_fusion',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'image_topic': LaunchConfiguration('image_topic'),
                'use_compressed': ParameterValue(LaunchConfiguration('use_compressed'), value_type=bool),
                'detector_backend': LaunchConfiguration('detector_backend'),
                'yolo_model': LaunchConfiguration('yolo_model'),
                'onnx_model': LaunchConfiguration('onnx_model'),
                'cam_height_m': ParameterValue(LaunchConfiguration('cam_height_m'), value_type=float),
                'cam_x_m': ParameterValue(LaunchConfiguration('cam_x_m'), value_type=float),
                'cam_pitch_deg': ParameterValue(LaunchConfiguration('cam_pitch_deg'), value_type=float),
                'enable_low_obstacles': ParameterValue(LaunchConfiguration('enable_low_obstacles'), value_type=bool),
            }],
        ),
    ])
