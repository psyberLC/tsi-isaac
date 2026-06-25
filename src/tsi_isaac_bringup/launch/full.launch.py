"""
tsi_isaac_bringup.full.launch.py
================================

Full stack: hardware (bringup) + EKF + SLAM + Nav2.

Composes:
  - tsi_isaac_bringup.bringup.launch.py
  - tsi_isaac_nav.ekf.launch.py        (when use_ekf:=true)
  - tsi_isaac_nav.rtabmap.launch.py    (when slam_backend:=rtabmap)
  - tsi_isaac_nav.nav2.launch.py

Args:
    slam_backend:= "rtabmap" (default) or "none".
    map:= path to a saved .yaml when slam_backend:=none
    use_ekf:= "true" (default). EKF owns odom->base_link TF and
              fuses wheel odom + L515 IMU yaw rate. Set false to
              fall back on raw wheel odometry only.
    enable_arm / enable_camera / enable_web:= "true"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_backend  = LaunchConfiguration('slam_backend')
    map_yaml      = LaunchConfiguration('map')
    use_ekf       = LaunchConfiguration('use_ekf')
    enable_arm    = LaunchConfiguration('enable_arm')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_web    = LaunchConfiguration('enable_web')

    declare_args = [
        DeclareLaunchArgument(
            'slam_backend', default_value='rtabmap',
            description='SLAM backend: "rtabmap" (default) or "none". '
                        'When "none", AMCL is started with a saved map.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Path to a saved map .yaml when slam_backend:=none.'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='When true, EKF owns odom->base_link TF. Set false '
                        'to fall back on raw wheel odometry only (e.g. if '
                        'EKF is misconfigured).'),
        DeclareLaunchArgument('enable_arm',    default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_web',    default_value='true'),
    ]

    # Hardware bringup; EKF flag is wired through.
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_bringup'),
                                  'launch', 'bringup.launch.py']),
        ]),
        launch_arguments={
            'use_ekf':        use_ekf,
            'enable_arm':     enable_arm,
            'enable_camera':  enable_camera,
            'enable_web':     enable_web,
        }.items(),
    )

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_nav'),
                                  'launch', 'ekf.launch.py']),
        ]),
        condition=LaunchConfigurationEquals('use_ekf', 'true'),
    )

    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_nav'),
                                  'launch', 'rtabmap.launch.py']),
        ]),
        condition=LaunchConfigurationEquals('slam_backend', 'rtabmap'),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_nav'),
                                  'launch', 'nav2.launch.py']),
        ]),
        launch_arguments={
            'slam_backend': slam_backend,
            'map':          map_yaml,
        }.items(),
    )

    return LaunchDescription(declare_args + [
        bringup,
        ekf,
        rtabmap,
        nav2,
    ])
