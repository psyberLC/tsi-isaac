"""
tsi_isaac_description.description.launch.py
===========================================

Launches robot_state_publisher with the bt-system meshless URDF
(primitive-geometry chassis, mecanum wheels, RoArm-M2-S arm, depth
camera mounted on the wrist with a 10 deg forward tilt) and a
joint_state_publisher that pins the arm to a "mapping home" pose
(shoulder = pi/2, others = 0) so the camera points forward.

Args:
    description_urdf_file:= path to tsi_isaac.urdf
                            (default: package-shipped URDF)
    description_joints_file:= path to joint_states.yaml
                              (default: package-shipped config)
    use_jsp:= "true" (default) -- run joint_state_publisher
              alongside, holding the arm at the mapping home pose
              until arm_node provides real joint feedback.
    use_sim_time:= "false" (default)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tsi_isaac_description')
    default_urdf   = os.path.join(pkg_share, 'urdf', 'tsi_isaac.urdf')
    default_joints = os.path.join(pkg_share, 'config', 'joint_states.yaml')

    description_urdf_file   = LaunchConfiguration('description_urdf_file')
    description_joints_file = LaunchConfiguration('description_joints_file')
    use_jsp                 = LaunchConfiguration('use_jsp')
    use_sim_time            = LaunchConfiguration('use_sim_time')

    # Read the URDF file at launch time and pass its contents as
    # the `robot_description` parameter. Reading at launch (not
    # via xacro Command) is simpler and the file is plain URDF.
    def _rsp_with_urdf(context, *args, **kwargs):
        path = description_urdf_file.perform(context)
        sim_time_str = use_sim_time.perform(context)
        with open(path, 'r') as f:
            urdf_text = f.read()
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': sim_time_str.lower() == 'true',
                'robot_description': urdf_text,
            }],
        )]

    rsp_action = OpaqueFunction(function=_rsp_with_urdf)

    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher', output='screen',
        # source_list is set via the YAML to a single dummy topic
        # name (see joint_states.yaml). It must NOT be an empty
        # list -- Humble's joint_state_publisher reads source_list
        # without declaring it first, and an empty YAML list arrives
        # as UNINITIALIZED, crashing the node.
        parameters=[description_joints_file,
                    {'use_sim_time': use_sim_time}],
        condition=IfCondition(use_jsp),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'description_urdf_file', default_value=default_urdf,
            description='Path to tsi_isaac.urdf.'),
        DeclareLaunchArgument(
            'description_joints_file', default_value=default_joints,
            description='Path to joint_states.yaml (initial joint positions).'),
        DeclareLaunchArgument(
            'use_jsp', default_value='true',
            description='Run joint_state_publisher alongside (provides '
                        '/joint_states with arm at mapping-home until '
                        'arm_node publishes its own).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock instead of wall time.'),

        rsp_action,
        jsp,
    ])
