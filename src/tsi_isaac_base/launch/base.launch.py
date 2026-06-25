"""
tsi_isaac_base.base.launch.py
=============================

Brings up just the mecanum base: control_node + driver_node +
odometry_node. Used by tsi_isaac_bringup or standalone for
hardware-only testing.

Args:
    base_params_file:= path to base.yaml (default: package's installed copy)
    publish_odom_tf:= "true" (default) or "false" -- when fusing
                       wheel odom with IMU through robot_localization,
                       the EKF owns the odom->base_link TF and this
                       node should not publish its own. The
                       tsi_isaac_bringup launch sets this based on
                       the use_ekf launch argument.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_base')
    default_params = os.path.join(pkg_share, 'config', 'base.yaml')

    base_params_file     = LaunchConfiguration('base_params_file')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf')

    publish_tf_typed = ParameterValue(publish_odom_tf, value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'base_params_file', default_value=default_params,
            description='Path to base.yaml.'),
        DeclareLaunchArgument(
            'publish_odom_tf', default_value='true',
            description='Whether odometry_node publishes the '
                        'odom->base_link TF. Set false when robot_localization '
                        'is providing the TF instead.'),

        Node(
            package='tsi_isaac_base', executable='control_node',
            name='tsi_isaac_control', output='screen',
            parameters=[base_params_file],
        ),
        Node(
            package='tsi_isaac_base', executable='driver_node',
            name='tsi_isaac_driver', output='screen',
            parameters=[base_params_file],
        ),
        Node(
            package='tsi_isaac_base', executable='odometry_node',
            name='tsi_isaac_odometry', output='screen',
            parameters=[base_params_file, {'publish_tf': publish_tf_typed}],
        ),
    ])
