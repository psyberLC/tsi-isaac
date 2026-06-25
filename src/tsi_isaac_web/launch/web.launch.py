"""
tsi_isaac_web.web.launch.py
===========================

Brings up the phone web UI server. Standalone-runnable, but
typically composed into tsi_isaac_bringup.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_web')
    default_params = os.path.join(pkg_share, 'config', 'web.yaml')

    web_params_file = LaunchConfiguration('web_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'web_params_file', default_value=default_params,
            description='Path to web.yaml.'),

        Node(
            package='tsi_isaac_web', executable='web_node',
            name='tsi_isaac_web', output='screen',
            parameters=[web_params_file],
        ),
    ])
