"""
tsi_isaac_nav.ekf.launch.py
===========================

robot_localization EKF, fusing /odom (from tsi_isaac_odometry) and
/imu/data_raw (from tsi_isaac_camera). When this node runs, it owns
the odom -> base_link TF; tsi_isaac_odometry must have its own
publish_tf disabled (handled by tsi_isaac_bringup based on the
use_ekf launch argument).

Args:
    ekf_params_file:= path to ekf_params.yaml
    use_sim_time:= "false" (default)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_nav')
    default_params = os.path.join(pkg_share, 'config', 'ekf_params.yaml')

    ekf_params_file  = LaunchConfiguration('ekf_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'ekf_params_file', default_value=default_params,
            description='Path to ekf_params.yaml.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock instead of wall time.'),

        Node(
            package='robot_localization', executable='ekf_node',
            name='ekf_filter_node', output='screen',
            parameters=[ekf_params_file, {'use_sim_time': use_sim_time}],
        ),
    ])
