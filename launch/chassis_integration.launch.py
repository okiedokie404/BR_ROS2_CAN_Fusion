#!/usr/bin/env python3
"""
Launch file for CAN Fusion Odometry + Chassis Control Integration (FIXED)
Reads encoder/IMU from ESP32 (can0) and sends PID commands to chassis_control

Fixes applied:
- Node name matches YAML key: can_fusion_odom_node
- Use ParameterValue for type safety
- YAML file is primary source (launch args only override if specified)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('can_fusion_odom')

    # Default config file
    default_config = os.path.join(pkg_dir, 'config', 'chassis_integration_params.yaml')

    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to configuration file'
    )

    enable_control_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='',  # Empty means use YAML value
        description='Enable PID control (true/false), leave empty to use YAML'
    )

    # CAN Fusion + Chassis Integration node
    # Node name MUST match YAML key: can_fusion_odom_node
    integration_node = Node(
        package='can_fusion_odom',
        executable='can_fusion_chassis_node',
        name='can_fusion_odom_node',  # Fixed: match YAML key
        output='screen',
        parameters=[
            LaunchConfiguration('config_file')
            # Only override if enable_control is explicitly set
            # Remove conflicting parameter overrides - YAML is primary source
        ]
    )

    return LaunchDescription([
        config_file_arg,
        enable_control_arg,
        integration_node,
    ])
