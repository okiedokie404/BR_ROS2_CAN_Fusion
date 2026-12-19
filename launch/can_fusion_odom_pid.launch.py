#!/usr/bin/env python3
"""
Launch file for CAN Fusion Odometry with PID velocity control
Reads encoder/IMU data and provides closed-loop velocity control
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

    # PID parameters
    enable_control_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='false',
        description='Enable PID control (true/false)'
    )

    linear_kp_arg = DeclareLaunchArgument(
        'linear_kp',
        default_value='1.0',
        description='Linear velocity PID Kp gain'
    )

    linear_ki_arg = DeclareLaunchArgument(
        'linear_ki',
        default_value='0.1',
        description='Linear velocity PID Ki gain'
    )

    linear_kd_arg = DeclareLaunchArgument(
        'linear_kd',
        default_value='0.05',
        description='Linear velocity PID Kd gain'
    )

    angular_kp_arg = DeclareLaunchArgument(
        'angular_kp',
        default_value='1.5',
        description='Angular velocity PID Kp gain'
    )

    angular_ki_arg = DeclareLaunchArgument(
        'angular_ki',
        default_value='0.1',
        description='Angular velocity PID Ki gain'
    )

    angular_kd_arg = DeclareLaunchArgument(
        'angular_kd',
        default_value='0.1',
        description='Angular velocity PID Kd gain'
    )

    # CAN Fusion Odometry + PID node
    can_fusion_odom_pid_node = Node(
        package='can_fusion_odom',
        executable='can_fusion_odom_pid_node',
        name='can_fusion_odom',
        output='screen',
        parameters=[{
            'can_interface': LaunchConfiguration('can_interface'),
            'can_bitrate': LaunchConfiguration('can_bitrate'),
            'frame_id': LaunchConfiguration('frame_id'),
            'pid.enable_control': LaunchConfiguration('enable_control'),
            'pid.linear.kp': LaunchConfiguration('linear_kp'),
            'pid.linear.ki': LaunchConfiguration('linear_ki'),
            'pid.linear.kd': LaunchConfiguration('linear_kd'),
            'pid.angular.kp': LaunchConfiguration('angular_kp'),
            'pid.angular.ki': LaunchConfiguration('angular_ki'),
            'pid.angular.kd': LaunchConfiguration('angular_kd'),
        }]
    )

    return LaunchDescription([
        can_interface_arg,
        can_bitrate_arg,
        frame_id_arg,
        enable_control_arg,
        linear_kp_arg,
        linear_ki_arg,
        linear_kd_arg,
        angular_kp_arg,
        angular_ki_arg,
        angular_kd_arg,
        can_fusion_odom_pid_node,
    ])
