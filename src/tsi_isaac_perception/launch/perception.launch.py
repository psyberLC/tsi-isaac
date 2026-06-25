"""
tsi_isaac_perception.perception.launch.py
=========================================

Brings up the L515 RGB-D + IMU driver. Static frames (base_link ->
camera_link etc.) are NOT handled here -- they're published by
robot_state_publisher from tsi_isaac_description's URDF.

Used by tsi_isaac_bringup or standalone for sensor-only testing.

Args:
    perception_params_file:= path to perception.yaml (default: package's installed copy)
    enable_camera:= "true"/"false" -- skip the L515 driver (testing without hardware)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_perception')
    default_params = os.path.join(pkg_share, 'config', 'perception.yaml')

    perception_params_file = LaunchConfiguration('perception_params_file')
    enable_camera          = LaunchConfiguration('enable_camera')

    return LaunchDescription([
        DeclareLaunchArgument(
            'perception_params_file', default_value=default_params,
            description='Path to perception.yaml.'),
        DeclareLaunchArgument(
            'enable_camera', default_value='true',
            description='Set false to skip camera_node (e.g. testing without an L515).'),

        Node(
            package='tsi_isaac_perception', executable='camera_node',
            name='tsi_isaac_camera', output='screen',
            parameters=[perception_params_file],
            condition=IfCondition(enable_camera),
        ),

        # Depth gate: forwards /camera/depth to /camera/depth_gated
        # only while the arm is at mapping-home (/arm/at_mapping_home).
        # RTAB-Map subscribes to the gated topic, so depth enters SLAM
        # only when the arm-mounted camera is in its mapping pose.
        Node(
            package='tsi_isaac_perception', executable='depth_gate_node',
            name='tsi_isaac_depth_gate', output='screen',
            condition=IfCondition(enable_camera),
        ),
    ])
