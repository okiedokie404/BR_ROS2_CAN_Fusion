#!/usr/bin/env python3
"""
Launch file for Mecanum Odometry + PID Control
- Reads encoder/IMU from can0 (ESP32)
- Controls mecanum chassis on can1 (DM drives)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    enable_control_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='false',
        description='Enable motor control (true/false) - SAFETY: disabled by default'
    )

    can0_interface_arg = DeclareLaunchArgument(
        'can0_interface',
        default_value='can0',
        description='CAN interface for sensors (ESP32)'
    )

    can1_interface_arg = DeclareLaunchArgument(
        'can1_interface',
        default_value='can1',
        description='CAN interface for motors (DM drives)'
    )

    # PID gain arguments
    vx_kp_arg = DeclareLaunchArgument('vx_kp', default_value='1.0')
    vx_ki_arg = DeclareLaunchArgument('vx_ki', default_value='0.1')
    vx_kd_arg = DeclareLaunchArgument('vx_kd', default_value='0.05')

    vy_kp_arg = DeclareLaunchArgument('vy_kp', default_value='1.0')
    vy_ki_arg = DeclareLaunchArgument('vy_ki', default_value='0.1')
    vy_kd_arg = DeclareLaunchArgument('vy_kd', default_value='0.05')

    wz_kp_arg = DeclareLaunchArgument('wz_kp', default_value='1.5')
    wz_ki_arg = DeclareLaunchArgument('wz_ki', default_value='0.1')
    wz_kd_arg = DeclareLaunchArgument('wz_kd', default_value='0.1')

    # Mecanum Odometry + PID node
    mecanum_node = Node(
        package='can_fusion_odom',
        executable='mecanum_odom_pid_node',
        name='mecanum_odom_pid',
        output='screen',
        parameters=[{
            'can0_interface': LaunchConfiguration('can0_interface'),
            'can1_interface': LaunchConfiguration('can1_interface'),
            'pid.enable_control': LaunchConfiguration('enable_control'),
            'pid.vx.kp': LaunchConfiguration('vx_kp'),
            'pid.vx.ki': LaunchConfiguration('vx_ki'),
            'pid.vx.kd': LaunchConfiguration('vx_kd'),
            'pid.vy.kp': LaunchConfiguration('vy_kp'),
            'pid.vy.ki': LaunchConfiguration('vy_ki'),
            'pid.vy.kd': LaunchConfiguration('vy_kd'),
            'pid.wz.kp': LaunchConfiguration('wz_kp'),
            'pid.wz.ki': LaunchConfiguration('wz_ki'),
            'pid.wz.kd': LaunchConfiguration('wz_kd'),
        }]
    )

    return LaunchDescription([
        enable_control_arg,
        can0_interface_arg,
        can1_interface_arg,
        vx_kp_arg, vx_ki_arg, vx_kd_arg,
        vy_kp_arg, vy_ki_arg, vy_kd_arg,
        wz_kp_arg, wz_ki_arg, wz_kd_arg,
        mecanum_node,
    ])
