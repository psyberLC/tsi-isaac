"""
tsi_isaac_bringup.bringup.launch.py
===================================

Hardware-only bringup. Composes:
  - tsi_isaac_base         (control + driver + odometry)
  - tsi_isaac_arm          (RoArm-M2-S serial)
  - tsi_isaac_perception   (L515 RGB-D + IMU)
  - tsi_isaac_description  (URDF + robot_state_publisher + joint_state_publisher)
  - tsi_isaac_web          (phone web UI)

Args:
    use_ekf:= "true" (default) -- when true, EKF owns odom->base_link
              TF and odometry_node skips publishing its own. Set
              false to fall back on raw wheel odometry only.
    enable_arm:= "true"
    enable_camera:= "true"
    enable_web:= "true"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression,
)
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_ekf       = LaunchConfiguration('use_ekf')
    enable_arm    = LaunchConfiguration('enable_arm')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_web    = LaunchConfiguration('enable_web')

    declare_args = [
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='When true, EKF owns odom->base_link TF; '
                        'odometry_node skips publishing its own. '
                        'Default true gives IMU-fused odometry (more '
                        'robust to wheel slip). Set false to fall back '
                        'on raw wheel odometry only.'),
        DeclareLaunchArgument('enable_arm',    default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_web',    default_value='true'),
    ]

    # If use_ekf is true, base's odometry_node should not publish
    # odom->base_link (EKF will). Otherwise it should.
    publish_odom_tf = PythonExpression(
        ["'false' if '", use_ekf, "' == 'true' else 'true'"]
    )

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_base'),
                                  'launch', 'base.launch.py']),
        ]),
        launch_arguments={'publish_odom_tf': publish_odom_tf}.items(),
    )

    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_arm'),
                                  'launch', 'arm.launch.py']),
        ]),
        condition=IfCondition(enable_arm),
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_perception'),
                                  'launch', 'perception.launch.py']),
        ]),
        launch_arguments={'enable_camera': enable_camera}.items(),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_description'),
                                  'launch', 'description.launch.py']),
        ]),
    )

    web_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('tsi_isaac_web'),
                                  'launch', 'web.launch.py']),
        ]),
        condition=IfCondition(enable_web),
    )

    return LaunchDescription(declare_args + [
        base_launch,
        arm_launch,
        perception_launch,
        description_launch,
        web_launch,
    ])
