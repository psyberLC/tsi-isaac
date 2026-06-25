"""
tsi_isaac_arm.arm.launch.py
===========================

Brings up just the RoArm-M2-S serial controller. Used by
tsi_isaac_bringup or standalone for arm-only testing.

Args:
    arm_params_file:= path to arm.yaml (default: package's installed copy)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_arm')
    default_params = os.path.join(pkg_share, 'config', 'arm.yaml')

    arm_params_file = LaunchConfiguration('arm_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'arm_params_file', default_value=default_params,
            description='Path to arm.yaml.'),

        Node(
            package='tsi_isaac_arm', executable='arm_node',
            name='tsi_isaac_arm', output='screen',
            parameters=[arm_params_file],
        ),
    ])
