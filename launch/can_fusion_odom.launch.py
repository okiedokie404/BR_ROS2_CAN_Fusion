#!/usr/bin/env python3
"""
Launch file for CAN Fusion Odometry ROS2 node
Reads encoder and IMU data from ESP32 via CAN bus
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can0',
        description='CAN interface name'
    )

    can_bitrate_arg = DeclareLaunchArgument(
        'can_bitrate',
        default_value='500000',
        description='CAN bitrate (must match ESP32: 500000 or 1000000)'
    )

    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='base_link',
        description='Frame ID for odometry'
    )

    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='100.0',
        description='Expected data rate from ESP32 (Hz)'
    )

    # CAN Fusion Odometry node
    can_fusion_odom_node = Node(
        package='can_fusion_odom',
        executable='can_fusion_odom_node',
        name='can_fusion_odom',
        output='screen',
        parameters=[{
            'can_interface': LaunchConfiguration('can_interface'),
            'can_bitrate': LaunchConfiguration('can_bitrate'),
            'frame_id': LaunchConfiguration('frame_id'),
            'publish_rate': LaunchConfiguration('publish_rate'),
        }]
    )

    return LaunchDescription([
        can_interface_arg,
        can_bitrate_arg,
        frame_id_arg,
        publish_rate_arg,
        can_fusion_odom_node,
    ])
