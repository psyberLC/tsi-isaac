"""
tsi_isaac_nav.rtabmap.launch.py
===============================

RTAB-Map RGB-D SLAM. A single node:
    rtabmap   subscribes to /camera/color, /camera/depth and
              /camera/color/camera_info directly (subscribe_depth
              mode) and runs its own internal synchronizer. Does the
              SLAM; publishes /map and the map->odom transform.

The separate rtabmap_sync/rgbd_sync node is intentionally NOT used:
it was emitting RGBDImage messages with an empty depth slot, which
left the occupancy grid blank. RTAB-Map's built-in subscribe_depth
path is the long-standing, well-tested route.

Args:
    rtabmap_params_file:= path to rtabmap_params.yaml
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
    default_params = os.path.join(pkg_share, 'config', 'rtabmap_params.yaml')

    rtabmap_params_file  = LaunchConfiguration('rtabmap_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # CRITICAL: do NOT add Python bool/int overrides for
    # stringly-typed RTAB-Map parameters here. RTAB-Map raises
    # InvalidParameterTypeException if a parameter declared as
    # string in yaml gets re-declared via a Python {bool} or
    # {int} dict here. Keep this `parameters=` list to the YAML
    # plus only standard ROS-typed parameters (use_sim_time,
    # subscribe_*, frame_id, etc.).
    # RTAB-Map subscribes to raw color + depth + camera_info
    # DIRECTLY and runs its own internal synchronizer. We do NOT
    # use the separate rgbd_sync node.
    #
    # Why: rgbd_sync was producing RGBDImage messages with an empty
    # depth slot (depth 0x0) despite depth flowing fine on
    # /camera/depth at 25 Hz with matching RELIABLE QoS. Both
    # approx and exact sync modes on rgbd_sync exhibited it. RTAB-
    # Map's built-in subscribe_depth path is the long-standing,
    # well-tested route and removes rgbd_sync as a failure point.
    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap', output='screen',
        parameters=[rtabmap_params_file, {
            'use_sim_time':     use_sim_time,
            'subscribe_rgbd':   False,
            'subscribe_depth':  True,
            'subscribe_rgb':    False,
            'subscribe_scan':   True,
            'frame_id':         'base_link',
            'odom_frame_id':    'odom',
            'map_frame_id':     'map',
            # NOTE: Mem/IncrementalMemory etc. live ONLY in YAML.
        }],
        remappings=[
            # subscribe_depth mode consumes these three directly.
            # depth + its camera_info come from the depth GATE
            # (/camera/depth_gated), which only forwards frames while
            # the arm is at mapping-home -- so SLAM ingests depth
            # only when the arm-mounted camera is in its mapping pose.
            # Colour is taken ungated (it does not drive the grid;
            # it is only used for visual features / loop closure, and
            # RTAB-Map tolerates colour without a matching depth).
            ('rgb/image',        '/camera/color'),
            ('depth/image',      '/camera/depth_gated'),
            ('rgb/camera_info',  '/camera/color/camera_info'),
            # subscribe_scan: the occupancy grid is built from this.
            ('scan',             '/scan'),
            ('odom',             '/odom'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rtabmap_params_file', default_value=default_params,
            description='Path to rtabmap_params.yaml.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock instead of wall time.'),
        rtabmap,
    ])
