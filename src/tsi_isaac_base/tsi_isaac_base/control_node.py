#!/usr/bin/env python3
"""
tsi_isaac_base.control_node
===========================

Mecanum inverse kinematics for the Isaac base. Subscribes
``/cmd_vel`` (geometry_msgs/Twist) and publishes ``/motor_targets``
(std_msgs/Float32MultiArray of 4 wheel velocities in encoder
ticks/s, in wheel order [M1, M2, M3, M4] = [FL, RL, FR, RR]).

The conversion is:

    body Twist (vx, vy, wz)        m/s,  m/s,  rad/s
        -> wheel angular velocities  rad/s, via mecanum IK
        -> wheel encoder rates       ticks/s, via wheel radius and ppr

Mecanum IK
----------
With the convention vx forward, vy left, wz CCW (REP-105):

    omega_FL =  (vx - vy - L*wz) / R
    omega_RL =  (vx + vy - L*wz) / R
    omega_FR =  (vx + vy + L*wz) / R
    omega_RR =  (vx - vy + L*wz) / R

where L = (wheel_base + track_width) / 2 is the lever arm and R is
the wheel radius.

Then ticks/s = (omega / 2π) * pulses_per_rev.

Watchdog
--------
If /cmd_vel goes silent for ``cmd_timeout`` seconds, this node sends
a zero-target message. The driver_node also has its own watchdog on
/motor_targets, but emitting zeros from here too means stale targets
don't sit in the control loop until the driver-side timeout fires.

Speed scaling
-------------
``speed`` (Float32 on /base/speed) scales every Twist (clamped 0.1
to 2.0). Used by the web UI to softly limit max velocity.
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, Bool
from geometry_msgs.msg import Twist


class ControlNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_control')

        # Robot geometry — must match the URDF and odometry_node.
        self.declare_parameter('wheel_base',       0.32)   # m, axle-to-axle
        self.declare_parameter('track_width',      0.26)   # m, left-to-right
        self.declare_parameter('wheel_radius_mm',  48.5)   # 97 mm dia / 2
        self.declare_parameter('pulses_per_rev',   2464)   # 11 lines × 4 quad × 56 gear

        # Twist normalisation. Beyond these values, IK output saturates
        # but doesn't break.
        self.declare_parameter('vx_max',           0.50)   # m/s
        self.declare_parameter('vy_max',           0.50)   # m/s
        self.declare_parameter('wz_max',           1.50)   # rad/s

        # Loop and timeouts.
        self.declare_parameter('publish_rate',     50.0)   # Hz; matches driver expectation
        self.declare_parameter('cmd_timeout',       0.5)   # s

        # Topics.
        self.declare_parameter('cmd_vel_topic',    'cmd_vel')
        self.declare_parameter('targets_topic',    'motor_targets')
        self.declare_parameter('speed_topic',      'base/speed')
        # Emergency-stop latch. A Bool true on this topic forces motor
        # output to zero UNCONDITIONALLY, ignoring cmd_vel, until a
        # Bool false is received. This path is honoured directly in
        # _publish_tick (control_node's own 50 Hz loop), so it works
        # even when Nav2 is CPU-saturated and slow to cancel a goal --
        # the estop does not depend on Nav2 responding at all.
        self.declare_parameter('estop_topic',      'estop')

        # Live speed multiplier.
        self.declare_parameter('speed',             1.0)   # 0.1..2.0

        # ---- resolve ----
        self.wheel_base   = float(self.get_parameter('wheel_base').value)
        self.track_width  = float(self.get_parameter('track_width').value)
        self.R            = float(self.get_parameter('wheel_radius_mm').value) / 1000.0
        self.ppr          = int(self.get_parameter('pulses_per_rev').value)
        self.vx_max       = float(self.get_parameter('vx_max').value)
        self.vy_max       = float(self.get_parameter('vy_max').value)
        self.wz_max       = float(self.get_parameter('wz_max').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.cmd_timeout  = float(self.get_parameter('cmd_timeout').value)
        self.speed        = float(self.get_parameter('speed').value)

        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        targets_topic = str(self.get_parameter('targets_topic').value)
        speed_topic   = str(self.get_parameter('speed_topic').value)
        estop_topic   = str(self.get_parameter('estop_topic').value)

        # Lever arm L for mecanum IK (matches odometry_node's r).
        self.L = (self.wheel_base / 2.0) + (self.track_width / 2.0)
        # Helper: omega -> ticks/s. omega is rad/s, ticks/rev is ppr.
        self._omega_to_ticks = self.ppr / (2.0 * math.pi)

        # State
        self._lock = threading.Lock()
        self._twist = (0.0, 0.0, 0.0)
        self._last_cmd_time = 0.0
        # Emergency-stop latch. While True, _publish_tick emits zero
        # motor targets regardless of cmd_vel. Starts False.
        self._estop = False

        # Pub / Sub
        self._targets_pub = self.create_publisher(
            Float32MultiArray, targets_topic, 10,
        )
        self.create_subscription(
            Twist, cmd_vel_topic, self._on_cmd_vel, 10,
        )
        self.create_subscription(
            Float32, speed_topic, self._on_speed, 10,
        )
        # Estop subscription. TRANSIENT_LOCAL so that if control_node
        # restarts while an estop is asserted, it immediately learns
        # the latched state and stays stopped (fail-safe).
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        _estop_qos = QoSProfile(depth=1)
        _estop_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            Bool, estop_topic, self._on_estop, _estop_qos,
        )

        self.create_timer(1.0 / self.publish_rate, self._publish_tick)

        self.get_logger().info(
            f'control_node up — subscribes "{cmd_vel_topic}" (Twist), '
            f'publishes "{targets_topic}" (Float32MultiArray[4] in ticks/s) '
            f'at {self.publish_rate:.0f} Hz. '
            f'L={self.L:.3f} m, R={self.R:.4f} m, ppr={self.ppr}.'
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            self._twist = (
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.angular.z),
            )
            self._last_cmd_time = time.time()

    def _on_estop(self, msg: Bool) -> None:
        """Set / clear the emergency-stop latch.

        On ASSERT (true): _publish_tick will emit zero from the next
        tick on, ignoring cmd_vel entirely.

        On RELEASE (false): we also CLEAR the stored twist and reset
        the cmd timestamp. This is essential -- while the latch was
        held, Nav2 (or teleop) may have kept publishing cmd_vel, and
        the last value sits in self._twist. Without clearing it the
        robot would lurch on that stale command the instant the latch
        lifts. After release the robot stays still until a FRESH
        cmd_vel arrives.
        """
        new_state = bool(msg.data)
        with self._lock:
            if new_state == self._estop:
                return
            self._estop = new_state
            if not new_state:
                # Releasing: drop any command buffered during the stop.
                self._twist = (0.0, 0.0, 0.0)
                self._last_cmd_time = 0.0
        self.get_logger().warn(
            'ESTOP ASSERTED -- motors forced to zero.'
            if new_state else
            'estop released -- motors will follow cmd_vel again '
            '(stale command cleared).'
        )

    def _on_speed(self, msg: Float32) -> None:
        # Clamp to safe range.
        v = float(msg.data)
        if v < 0.1: v = 0.1
        if v > 2.0: v = 2.0
        with self._lock:
            self.speed = v

    def _publish_tick(self) -> None:
        with self._lock:
            estop = self._estop
            vx, vy, wz = self._twist
            last = self._last_cmd_time
            scale = self.speed

        # EMERGENCY STOP takes absolute priority. While the latch is
        # held we publish an explicit all-zero motor target every
        # tick and skip all IK -- nothing in cmd_vel can override it.
        # This runs on control_node's own 50 Hz timer, independent of
        # Nav2, so it is reliable even when Nav2 is CPU-saturated.
        if estop:
            zero = Float32MultiArray()
            zero.data = [0.0, 0.0, 0.0, 0.0]
            self._targets_pub.publish(zero)
            return

        if last == 0.0 or (time.time() - last) > self.cmd_timeout:
            vx = vy = wz = 0.0

        # Apply speed scaling and saturation clamp.
        vx = max(-self.vx_max, min(self.vx_max, vx * scale))
        vy = max(-self.vy_max, min(self.vy_max, vy * scale))
        wz = max(-self.wz_max, min(self.wz_max, wz * scale))

        # Mecanum IK -> wheel angular velocities (rad/s).
        # Convention: vx forward, vy left, wz CCW.
        # M1=FL, M2=RL, M3=FR, M4=RR.
        omega_fl = (vx - vy - self.L * wz) / self.R
        omega_rl = (vx + vy - self.L * wz) / self.R
        omega_fr = (vx + vy + self.L * wz) / self.R
        omega_rr = (vx - vy + self.L * wz) / self.R

        # Convert to ticks/s.
        ticks_fl = omega_fl * self._omega_to_ticks
        ticks_rl = omega_rl * self._omega_to_ticks
        ticks_fr = omega_fr * self._omega_to_ticks
        ticks_rr = omega_rr * self._omega_to_ticks

        msg = Float32MultiArray()
        msg.data = [ticks_fl, ticks_rl, ticks_fr, ticks_rr]
        self._targets_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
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
