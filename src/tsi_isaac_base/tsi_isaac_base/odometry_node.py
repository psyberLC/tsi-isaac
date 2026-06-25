#!/usr/bin/env python3
"""
tsi_isaac_base.odometry_node
==========================

Wheel odometry for the Isaac Manual mecanum base.

Subscribes:
  /motor_encoders   std_msgs/Int32MultiArray  (4 sign-corrected ticks
                                               since last publish, in
                                               wheel order M1..M4 =
                                               FL, RL, FR, RR)

Publishes:
  /odom             nav_msgs/Odometry         (in odom -> base_link)

Transforms:
  odom -> base_link   (only when ``publish_tf`` is true)

When you fuse this with an IMU through ``robot_localization``'s EKF,
set ``publish_tf: false`` on this node and let the EKF own the
odom -> base_link TF instead. With no EKF, set ``publish_tf: true``
and use this directly as the localization source.

Mecanum forward kinematics
--------------------------
Given the four wheel linear displacements Ds_i (m) over the same
measurement interval, with wheel order M1..M4 = FL, RL, FR, RR, the
body-frame displacement is:

  Dx     =  (+Ds1 + Ds2 + Ds3 + Ds4) / 4
  Dy     =  (-Ds1 + Ds2 + Ds3 - Ds4) / 4
  Dtheta =  (-Ds1 - Ds2 + Ds3 + Ds4) / (4 * r)

where r = wheel_base/2 + track_width/2 (the same lever-arm as in
control_node's inverse kinematics, kept consistent here).

Body deltas are then integrated through the current heading into the
odom frame.

Notes on the encoder source
---------------------------
driver_node publishes the delta from the Quad-MD's 0x10..0x13
"per-period" encoder registers at ``enc_pub_rate`` Hz (default 5 Hz).
The numeric value is "ticks since the last read", so we don't need to
know an internal sample rate -- we just need the wheel radius and the
pulses-per-revolution constant set by ``configure_mode1`` on the
board. With the default 520 motor / 11-line encoder / 30:1 gearbox,
P = 11 * 30 = 330 ticks per output revolution.

Initial covariances are placeholders. Tune them by recording odometry
during a known-trajectory drive (e.g. 1 m straight, 90 deg in place)
and looking at the residuals.
"""

import math
import threading
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

try:
    from tf2_ros import TransformBroadcaster
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        'tf2_ros is required for odometry_node. '
        'Install with: sudo apt install ros-$ROS_DISTRO-tf2-ros'
    ) from exc


def _yaw_to_quat(yaw: float):
    """Z-only rotation -> (x, y, z, w) quaternion. Mecanum is planar."""
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


class WheelOdometryNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_odometry')

        # ---------------- Geometry ----------------
        # Same convention as control_node so the two stay coherent.
        self.declare_parameter('wheel_base',  0.32)   # m
        self.declare_parameter('track_width', 0.26)   # m
        self.declare_parameter('wheel_radius_mm', 48.5)   # 97 mm dia / 2

        # Pulses per output-shaft revolution. The 520 motor (1:56
        # gearbox variant, 205 RPM rated) carries an 11-line magnetic
        # encoder on the motor shaft (before the gearbox). With
        # quadrature decoding inside the firmware:
        #   ticks per output rev = 11 lines × 4 quadrature × 56 gear = 2464
        # Verified empirically by a calibration sweep: M2 at PWM=1500
        # reads ~7864 ticks/s, which corresponds to 191 RPM at the
        # output -- 93% of the rated 205 RPM. Consistent.
        self.declare_parameter('pulses_per_rev', 2464)

        # Encoder convention: which raw indices are M1..M4 in the
        # incoming message? driver_node already applies enc_sign_*,
        # so by default this is identity; we keep it as a knob in
        # case a downstream rewires.
        # The default [0,1,2,3] reads the message data straight as
        # [M1, M2, M3, M4] = [FL, RL, FR, RR].
        self.declare_parameter('motor_index_fl', 0)
        self.declare_parameter('motor_index_rl', 1)
        self.declare_parameter('motor_index_fr', 2)
        self.declare_parameter('motor_index_rr', 3)

        # ---------------- Topics & frames ----------------
        self.declare_parameter('encoder_topic', 'motor_encoders')
        self.declare_parameter('odom_topic',    'odom')
        self.declare_parameter('odom_frame',    'odom')
        self.declare_parameter('base_frame',    'base_link')

        # ---------------- TF behaviour ----------------
        # If you run the EKF (robot_localization), set this false and
        # let the EKF publish odom -> base_link instead. With no EKF,
        # leave true so Nav2 has the transform.
        self.declare_parameter('publish_tf', True)

        # Odometry publish rate (we re-publish even if no new encoder
        # message has arrived, so downstream consumers see a recent
        # timestamp). At 5 Hz encoders, 10 Hz odometry is plenty.
        self.declare_parameter('publish_rate', 10.0)

        # Reset pose to (0,0,0) on this many seconds of all-zero
        # encoder messages? Useful when bringing the robot up: avoids
        # integrating noise during boot before the user moves it.
        # Set to 0 to disable.
        self.declare_parameter('idle_reset_sec', 0.0)

        # ---------------- Covariances ----------------
        # Diagonal entries for the 6x6 pose / twist covariance blocks.
        # Order: [x, y, z, roll, pitch, yaw]. For a planar mecanum, z,
        # roll, pitch are nominally zero with very high confidence;
        # the EKF will treat them as constraints.
        self.declare_parameter('pose_cov_xy',     0.05)   # m^2
        self.declare_parameter('pose_cov_yaw',    0.10)   # rad^2
        self.declare_parameter('pose_cov_planar', 1e6)    # z/roll/pitch
        self.declare_parameter('twist_cov_xy',    0.10)   # (m/s)^2
        self.declare_parameter('twist_cov_yaw',   0.20)   # (rad/s)^2
        self.declare_parameter('twist_cov_planar', 1e6)

        # ---- resolve ----
        self.wheel_base   = float(self.get_parameter('wheel_base').value)
        self.track_width  = float(self.get_parameter('track_width').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius_mm').value) / 1000.0
        self.ppr          = int(self.get_parameter('pulses_per_rev').value)
        self.idx_fl = int(self.get_parameter('motor_index_fl').value)
        self.idx_rl = int(self.get_parameter('motor_index_rl').value)
        self.idx_fr = int(self.get_parameter('motor_index_fr').value)
        self.idx_rr = int(self.get_parameter('motor_index_rr').value)

        encoder_topic     = str(self.get_parameter('encoder_topic').value)
        odom_topic        = str(self.get_parameter('odom_topic').value)
        self.odom_frame   = str(self.get_parameter('odom_frame').value)
        self.base_frame   = str(self.get_parameter('base_frame').value)

        self.publish_tf   = bool(self.get_parameter('publish_tf').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.idle_reset_sec = float(self.get_parameter('idle_reset_sec').value)

        self.pose_cov_xy     = float(self.get_parameter('pose_cov_xy').value)
        self.pose_cov_yaw    = float(self.get_parameter('pose_cov_yaw').value)
        self.pose_cov_planar = float(self.get_parameter('pose_cov_planar').value)
        self.twist_cov_xy     = float(self.get_parameter('twist_cov_xy').value)
        self.twist_cov_yaw    = float(self.get_parameter('twist_cov_yaw').value)
        self.twist_cov_planar = float(self.get_parameter('twist_cov_planar').value)

        # Lever arm r used in the mecanum kinematics (matches control_node).
        self.r = (self.wheel_base / 2.0) + (self.track_width / 2.0)
        # Tick-to-metre conversion (per wheel, per tick).
        self.metres_per_tick = (2.0 * math.pi * self.wheel_radius) / float(self.ppr)

        # ---------------- State ----------------
        self._lock = threading.Lock()
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        # Latest body-frame velocities (m/s, rad/s) -- last interval estimate.
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        # Track when we last got an encoder message and what its timestamp was,
        # for Δt computation between successive deltas.
        self._last_enc_ros_time: Optional[RclpyTime] = None
        self._last_enc_wall_time: Optional[float] = None

        # ---------------- ROS I/O ----------------
        self.create_subscription(
            Int32MultiArray, encoder_topic, self._on_encoders, 10,
        )
        self._odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self._tf_bcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_timer(1.0 / max(1.0, self.publish_rate), self._publish_loop)

        self.get_logger().info(
            f'odometry_node up — wheel_base={self.wheel_base:.3f} m, '
            f'track_width={self.track_width:.3f} m, r={self.r:.3f} m, '
            f'wheel_radius={self.wheel_radius*1000:.1f} mm, ppr={self.ppr}, '
            f'mpt={self.metres_per_tick*1e6:.2f} um/tick. '
            f'publish_tf={self.publish_tf}'
        )

    # ================================================================ #
    # Subscriber: integrate one batch of encoder deltas into the pose
    # ================================================================ #

    def _on_encoders(self, msg: Int32MultiArray) -> None:
        if len(msg.data) < 4:
            self.get_logger().warn(
                f'encoder message has only {len(msg.data)} values; need 4',
                throttle_duration_sec=2.0,
            )
            return

        # driver_node publishes Δticks since the previous read of the
        # same registers. So per-tick translation is geometric only --
        # we don't need a Δt to integrate position. We DO need Δt to
        # estimate velocity for /odom.twist, so use wall time as a
        # proxy for the inter-message interval (more stable than ROS
        # time when sim_time is mixed in).
        now_wall = time.time()
        if self._last_enc_wall_time is None:
            dt = 0.0
        else:
            dt = max(1e-6, now_wall - self._last_enc_wall_time)
        self._last_enc_wall_time = now_wall

        try:
            t_fl = int(msg.data[self.idx_fl])
            t_rl = int(msg.data[self.idx_rl])
            t_fr = int(msg.data[self.idx_fr])
            t_rr = int(msg.data[self.idx_rr])
        except IndexError:
            return

        # Wheel linear displacement (m).
        ds_fl = t_fl * self.metres_per_tick
        ds_rl = t_rl * self.metres_per_tick
        ds_fr = t_fr * self.metres_per_tick
        ds_rr = t_rr * self.metres_per_tick

        # Mecanum forward kinematics. Wheel order matches
        # control_node: M1=FL, M2=RL, M3=FR, M4=RR. Sign convention
        # for FL/FR is the standard "positive wheel rolls forward".
        # ds1=FL, ds2=RL, ds3=FR, ds4=RR.
        dx_b = ( ds_fl + ds_rl + ds_fr + ds_rr) / 4.0
        dy_b = (-ds_fl + ds_rl + ds_fr - ds_rr) / 4.0
        dyaw = (-ds_fl - ds_rl + ds_fr + ds_rr) / (4.0 * self.r)

        # Integrate using mid-step heading for smoother turns.
        with self._lock:
            mid_yaw = self._yaw + 0.5 * dyaw
            cos_y = math.cos(mid_yaw)
            sin_y = math.sin(mid_yaw)
            self._x   += dx_b * cos_y - dy_b * sin_y
            self._y   += dx_b * sin_y + dy_b * cos_y
            self._yaw  = math.atan2(
                math.sin(self._yaw + dyaw),
                math.cos(self._yaw + dyaw),
            )

            # Velocities from this batch (body frame).
            if dt > 0.0:
                self._vx = dx_b / dt
                self._vy = dy_b / dt
                self._wz = dyaw / dt
            # Else leave previous estimate in place (avoids /0).

    # ================================================================ #
    # Publish loop: emit /odom (and optionally TF) at a steady rate
    # ================================================================ #

    def _publish_loop(self) -> None:
        with self._lock:
            x, y, yaw = self._x, self._y, self._yaw
            vx, vy, wz = self._vx, self._vy, self._wz

        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = _yaw_to_quat(yaw)

        # ---- /odom ----
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id  = self.base_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x  = vx
        msg.twist.twist.linear.y  = vy
        msg.twist.twist.angular.z = wz
        # 6x6 row-major covariance: [x, y, z, roll, pitch, yaw].
        msg.pose.covariance = self._cov_diag(
            self.pose_cov_xy, self.pose_cov_xy, self.pose_cov_planar,
            self.pose_cov_planar, self.pose_cov_planar, self.pose_cov_yaw,
        )
        msg.twist.covariance = self._cov_diag(
            self.twist_cov_xy, self.twist_cov_xy, self.twist_cov_planar,
            self.twist_cov_planar, self.twist_cov_planar, self.twist_cov_yaw,
        )
        self._odom_pub.publish(msg)

        # ---- TF (optional) ----
        if self._tf_bcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id  = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf_bcaster.sendTransform(tf)

    @staticmethod
    def _cov_diag(*diag) -> List[float]:
        n = len(diag)
        out = [0.0] * (n * n)
        for i, v in enumerate(diag):
            out[i * (n + 1)] = float(v)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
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
