#!/usr/bin/env python3
"""
tsi_isaac_perception.depth_gate_node
====================================

Gates the depth feed into SLAM on the arm's pose.

Why it exists
-------------
The RealSense L515 is mounted on the arm wrist. RTAB-Map should only
ingest depth while the arm is parked in its mapping-home pose. The
moment the arm moves to grab something, the camera points at the
floor, the target object, or the gripper itself -- every such frame
would flood the SLAM occupancy grid with garbage geometry that does
not correspond to real, fixed obstacles.

This node sits between camera_node and RTAB-Map:

    /camera/depth              --\
    /camera/depth/camera_info  ---+--> [gate] --> /camera/depth_gated
    /arm/at_mapping_home       --/                /camera/depth_gated/camera_info

When the arm is at mapping-home the gate forwards depth and its
camera_info unchanged. When the arm is anywhere else the gate simply
drops the frames -- RTAB-Map's synchroniser then has no depth to act
on, so it holds the map it already has and stops adding to it. When
the arm returns home, forwarding resumes and mapping continues.

The colour stream is NOT gated -- the web UI still shows live colour
regardless of arm pose. Only the SLAM depth path is gated.

Fail-safe
---------
The gate starts CLOSED (arm assumed not-home) and only opens once it
has received an explicit `true` on /arm/at_mapping_home. On robot
activation the arm auto-drives into the home pose; during those few
seconds the arm is moving and the flag is false, so the gate stays
shut and no transient garbage enters the map. arm_node publishes the
flag latched (TRANSIENT_LOCAL), so this node learns the current state
immediately even if it starts after arm_node.

Subscribes:
  /camera/depth               sensor_msgs/Image
  /camera/depth/camera_info   sensor_msgs/CameraInfo
  /arm/at_mapping_home        std_msgs/Bool   (latched)

Publishes:
  /camera/depth_gated              sensor_msgs/Image
  /camera/depth_gated/camera_info  sensor_msgs/CameraInfo
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
)

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool


class DepthGateNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_depth_gate')

        self.declare_parameter('depth_in',        'camera/depth')
        self.declare_parameter('depth_info_in',   'camera/depth/camera_info')
        self.declare_parameter('depth_out',       'camera/depth_gated')
        self.declare_parameter('depth_info_out',  'camera/depth_gated/camera_info')
        self.declare_parameter('at_home_topic',   'arm/at_mapping_home')

        depth_in       = str(self.get_parameter('depth_in').value)
        depth_info_in  = str(self.get_parameter('depth_info_in').value)
        depth_out      = str(self.get_parameter('depth_out').value)
        depth_info_out = str(self.get_parameter('depth_info_out').value)
        at_home_topic  = str(self.get_parameter('at_home_topic').value)

        # FAIL-SAFE: closed until an explicit `true` arrives.
        self._open = False

        # camera_node publishes depth + depth camera_info RELIABLE.
        # Match that so the subscriptions actually connect, and
        # forward on the same QoS so RTAB-Map (which we leave to
        # subscribe with its own settings) sees a consistent stream.
        depth_qos = QoSProfile(
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self._depth_pub = self.create_publisher(
            Image, depth_out, depth_qos)
        self._info_pub = self.create_publisher(
            CameraInfo, depth_info_out, depth_qos)

        self.create_subscription(
            Image, depth_in, self._on_depth, depth_qos)
        self.create_subscription(
            CameraInfo, depth_info_in, self._on_info, depth_qos)

        # /arm/at_mapping_home is published latched (TRANSIENT_LOCAL)
        # by arm_node; match it so a late start still gets the
        # current value.
        home_qos = QoSProfile(depth=1)
        home_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            Bool, at_home_topic, self._on_at_home, home_qos)

        self.get_logger().info(
            f'depth_gate up. {depth_in} -> {depth_out} '
            f'(gated on {at_home_topic}; starts CLOSED).'
        )

    def _on_at_home(self, msg: Bool) -> None:
        new_state = bool(msg.data)
        if new_state != self._open:
            self._open = new_state
            self.get_logger().info(
                f'depth gate {"OPEN -- depth flowing to SLAM" if self._open else "CLOSED -- depth blocked from SLAM"}'
            )

    def _on_depth(self, msg: Image) -> None:
        # Forward the depth frame only while the gate is open.
        if self._open:
            self._depth_pub.publish(msg)

    def _on_info(self, msg: CameraInfo) -> None:
        # Gate camera_info alongside depth so RTAB-Map's synchroniser
        # sees a consistent (depth + camera_info) pair or neither.
        if self._open:
            self._info_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DepthGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
