"""
tsi_isaac_nav.nav2.launch.py
============================

The Nav2 stack: depthimage_to_laserscan + the seven Nav2 servers
launched DIRECTLY rather than via nav2_bringup's navigation_launch.py.

Why direct: nav2_bringup's launch wraps the YAML through
RewrittenYaml to inject the namespace, and on this Humble build
that wrapping strips the nested-form DWB critics under
controller_server (the result is "No critics defined for FollowPath"
at activation). The SAME YAML works when fed directly to
controller_server as a plain ParameterFile.

This file shadows what navigation_launch.py does, but feeds the
YAML directly to each Nav2 node -- no RewrittenYaml in the chain.

Args:
    nav2_params_file:= path to nav2_params.yaml
    d2s_params_file:= path to d2s_params.yaml
    slam_backend:= "rtabmap" (default) or "none" (use AMCL with a saved map)
    map:= path to .yaml when slam_backend:=none
    use_sim_time:= "false" (default)
    autostart:= "true" (default)
    log_level:= "info" (default)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_nav')
    default_params  = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_d2s     = os.path.join(pkg_share, 'config', 'd2s_params.yaml')

    # NOTE: this launch arg is named `nav2_params_file` (not the
    # generic `params_file`) on purpose. Launch arguments share a
    # single namespace across all included sub-launches; the
    # bringup composes base + arm + perception + web + nav2, and
    # each had its own DeclareLaunchArgument('params_file', ...).
    # The first declaration wins, which meant nav2's controller_server
    # was getting tsi_isaac_base's base.yaml as its --params-file
    # (no critics defined => activation failed). Unique arg names
    # per package prevent that collision.
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    d2s_params_file  = LaunchConfiguration('d2s_params_file')
    slam_backend     = LaunchConfiguration('slam_backend')
    map_yaml         = LaunchConfiguration('map')
    use_sim_time     = LaunchConfiguration('use_sim_time')
    autostart        = LaunchConfiguration('autostart')
    log_level        = LaunchConfiguration('log_level')

    declare_args = [
        DeclareLaunchArgument(
            'nav2_params_file', default_value=default_params,
            description='Path to nav2_params.yaml.'),
        DeclareLaunchArgument(
            'd2s_params_file', default_value=default_d2s,
            description='Path to d2s_params.yaml.'),
        DeclareLaunchArgument(
            'slam_backend', default_value='rtabmap',
            description='SLAM backend: "rtabmap" or "none". '
                        'When "none", AMCL is started with the map argument.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Path to a saved map .yaml; required when slam_backend:=none.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock instead of wall time.'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Auto-activate Nav2 lifecycle nodes after configure.'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='Log level for Nav2 nodes.'),
    ]

    # Same params dict gets passed to every Nav2 lifecycle node; each
    # node reads only the section that matches its name. Critically,
    # we pass `params_file` directly (a LaunchConfiguration that
    # resolves to an absolute path) -- NOT through RewrittenYaml.
    nav2_params = [nav2_params_file, {'use_sim_time': use_sim_time}]
    log_args = ['--ros-args', '--log-level', log_level]

    # depthimage_to_laserscan -- produces /scan from /camera/depth.
    d2s = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        parameters=[d2s_params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            # depthimage_to_laserscan consumes the GATED depth topic
            # (/camera/depth_gated) so the /scan -- and therefore
            # RTAB-Map's occupancy grid, which is built from /scan --
            # only updates while the arm is at mapping-home. When the
            # arm moves off-home the gated depth stops, the scan
            # stops, and the grid holds. camera_info likewise comes
            # from the gated topic so the pair stays consistent.
            #
            # SAFETY ASSUMPTION: /scan also feeds Nav2's costmaps, so
            # while the arm is off-home Nav2's live obstacle data
            # goes stale. This is acceptable ONLY under the intended
            # operating pattern -- the arm moves to grab things while
            # the robot is STOPPED. Do NOT drive the robot with the
            # arm off mapping-home: with the scan gated, Nav2 would
            # be navigating partially blind. If drive-with-arm-out is
            # ever needed, split this into a live scan for Nav2 and a
            # separate gated scan for RTAB-Map's grid.
            ('depth',             '/camera/depth_gated'),
            ('depth_camera_info', '/camera/depth_gated/camera_info'),
            # depthimage_to_laserscan publishes the RAW scan; the
            # scan_filter node below cleans it and republishes the
            # final /scan that RTAB-Map and the costmaps consume.
            ('scan',              '/scan_raw'),
        ],
    )

    # scan_filter -- cleans the raw scan before any consumer sees it.
    # depthimage_to_laserscan emits depth-dropout columns as bogus
    # max-range rays; RTAB-Map ray-tracing would clear those as free
    # space, carving false corridors through real obstacles.
    # scan_filter rewrites near-max-range "no real hit" rays to +inf
    # (which ray-tracing does not clear along). It sits transparently
    # in the path: /scan_raw -> scan_filter -> /scan, so RTAB-Map and
    # both Nav2 costmaps need no change -- they still read /scan.
    scan_filter = Node(
        package='tsi_isaac_nav', executable='scan_filter_node',
        name='tsi_isaac_scan_filter', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=log_args,
    )

    # ---- The seven Nav2 lifecycle nodes ----
    controller_server = Node(
        package='nav2_controller', executable='controller_server',
        name='controller_server', output='screen',
        parameters=nav2_params, arguments=log_args,
    )
    smoother_server = Node(
        package='nav2_smoother', executable='smoother_server',
        name='smoother_server', output='screen',
        parameters=nav2_params, arguments=log_args,
    )
    planner_server = Node(
        package='nav2_planner', executable='planner_server',
        name='planner_server', output='screen',
        parameters=nav2_params, arguments=log_args,
    )
    behavior_server = Node(
        package='nav2_behaviors', executable='behavior_server',
        name='behavior_server', output='screen',
        parameters=nav2_params, arguments=log_args,
    )
    # bt_navigator gets an extra param override: point both BT XML
    # paths at our bounded-recovery tree (in this package's installed
    # behavior_trees/ dir) instead of Nav2's stock infinite-retry
    # tree. The stock tree loops forever on an unreachable goal; ours
    # caps recovery at 3 rounds then ABORTs, so the goal cleanly
    # fails. Passed as a Python dict AFTER the YAML so it wins.
    bounded_bt = os.path.join(
        pkg_share, 'behavior_trees',
        'navigate_to_pose_bounded_recovery.xml')
    bt_navigator = Node(
        package='nav2_bt_navigator', executable='bt_navigator',
        name='bt_navigator', output='screen',
        parameters=nav2_params + [{
            'default_nav_to_pose_bt_xml':      bounded_bt,
            'default_nav_through_poses_bt_xml': bounded_bt,
        }],
        arguments=log_args,
    )
    waypoint_follower = Node(
        package='nav2_waypoint_follower', executable='waypoint_follower',
        name='waypoint_follower', output='screen',
        parameters=nav2_params, arguments=log_args,
    )
    velocity_smoother = Node(
        package='nav2_velocity_smoother', executable='velocity_smoother',
        name='velocity_smoother', output='screen',
        parameters=nav2_params, arguments=log_args,
    )

    # Lifecycle manager: knows the order to bring nodes up.
    lifecycle_nodes_navigation = [
        'controller_server', 'smoother_server', 'planner_server',
        'behavior_server', 'bt_navigator', 'waypoint_follower',
        'velocity_smoother',
    ]
    lifecycle_manager_nav = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart':    autostart,
            'bond_timeout': 10.0,
            'node_names':   lifecycle_nodes_navigation,
        }],
        arguments=log_args,
    )

    # AMCL + map_server, only when slam_backend:=none. RTAB-Map
    # publishes its own /map and map->odom TF when active.
    map_server = Node(
        package='nav2_map_server', executable='map_server',
        name='map_server', output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
        arguments=log_args,
        condition=LaunchConfigurationEquals('slam_backend', 'none'),
    )
    amcl = Node(
        package='nav2_amcl', executable='amcl',
        name='amcl', output='screen',
        parameters=nav2_params, arguments=log_args,
        condition=LaunchConfigurationEquals('slam_backend', 'none'),
    )
    lifecycle_nodes_localization = ['map_server', 'amcl']
    lifecycle_manager_loc = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart':    autostart,
            'bond_timeout': 10.0,
            'node_names':   lifecycle_nodes_localization,
        }],
        arguments=log_args,
        condition=LaunchConfigurationEquals('slam_backend', 'none'),
    )

    # Goal-cancel bridge from /web/cancel_goal -> NavigateToPose action.
    goal_bridge = Node(
        package='tsi_isaac_nav', executable='goal_bridge_node',
        name='tsi_isaac_goal_bridge', output='screen',
    )

    return LaunchDescription(declare_args + [
        d2s,
        scan_filter,
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager_nav,
        map_server,
        amcl,
        lifecycle_manager_loc,
        goal_bridge,
    ])
