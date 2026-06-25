#!/usr/bin/env python3
"""
tsi_isaac_base.driver_node
==========================

Closed-loop velocity controller for the four mecanum wheels. Owns
the I²C bus (Quad-MD board at 0x26) exclusively.

Subscribes:
    /motor_targets   std_msgs/Float32MultiArray
                     Four wheel velocities in **encoder ticks per
                     second**, in wheel order [M1, M2, M3, M4] =
                     [FL, RL, FR, RR]. Sign convention: positive
                     means the wheel rolls forward in its
                     contribution to the robot's body frame.

Publishes:
    /motor_encoders     std_msgs/Int32MultiArray  (sign-corrected)
                        Per-period delta ticks since last cycle.
                        100 Hz to match the control loop.
    /motor_pwm_debug    std_msgs/Int16MultiArray
                        Last PWM commands sent to the board, for
                        introspection / logging. Same rate as the
                        control loop. Subscribers don't need to
                        match QoS strictly; this is for debugging.

Architecture
------------
At ``control_rate`` Hz:

    1. Read encoder deltas from registers 0x10..0x13 (one I²C read
       per motor; vendor format MSB-LSB int16, sign-corrected by
       per-motor enc_sign_*).
    2. Convert deltas to ticks/sec using wall-time dt since the
       previous read.
    3. For each wheel i, compute the PI control law:
           target_i = self._target[i]           (ticks/s, signed)
           ff_i     = motor_calib.pwm_for_velocity(i, target_i)
           if |target_i| < MIN_TICKS_PER_SEC:
               pwm_i = 0; reset integrator_i
           else:
               error    = target_i - measured_i
               integral = clamp(integral + Ki * error * dt, ±anti_windup_max)
               correction = Kp * error + integral
               pwm_i = ff_i + correction (with sign of stiction floor)
               clamp |pwm_i| to PWM_MAX
    4. Write all four PWMs in one I²C transaction (register 0x07).
    5. Publish /motor_encoders and /motor_pwm_debug.

Watchdog: if no /motor_targets has arrived in ``cmd_timeout``
seconds, all targets reset to zero (PWM=0, integrator reset) on
the next cycle. The controller cleanly stops the robot when the
upstream `control_node` dies, when /cmd_vel goes silent, or when
the watchdog upstream of /motor_targets fires.

Per-motor sign correction: ``enc_sign_m1..m4`` flips the sign of the
raw encoder reading for wheels whose physical mounting reverses the
polarity vs the firmware's expectation. The same sign correction is
NOT applied to PWM output -- that direction is handled in
``control_node`` via the kinematics matrix and the wheel order
agreement [M1=FL, M2=RL, M3=FR, M4=RR].

I²C bus utilization
-------------------
At 100 Hz, the loop performs 4 reads (encoder regs) + 1 write (PWM
reg) = 5 I²C transactions × ~250 µs each ≈ 1.25 ms of bus time per
cycle. The cycle is 10 ms. We're using 12.5% of bus time at the I²C
layer, ~6% at 100 kbps SMBus standard speed. Headroom for
diagnostic reads or higher loop rates if needed later.
"""

import threading
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Int16MultiArray, Int32MultiArray

try:
    from .motor_driver import MotorDriver
    from .motor_calib import (
        pwm_for_velocity,
        stiction_pwm_for,
        MIN_TICKS_PER_SEC,
        PWM_MAX,
        N_MOTORS,
    )
except ImportError:  # pragma: no cover  (script invocation fallback)
    from tsi_isaac_base.motor_driver import MotorDriver
    from tsi_isaac_base.motor_calib import (
        pwm_for_velocity,
        stiction_pwm_for,
        MIN_TICKS_PER_SEC,
        PWM_MAX,
        N_MOTORS,
    )


class DriverNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_driver')

        # ------- Hardware ------- #
        self.declare_parameter('i2c_bus',       7)
        self.declare_parameter('i2c_addr',      0x26)

        # ------- Topics --------- #
        self.declare_parameter('targets_topic',     'motor_targets')
        self.declare_parameter('encoder_topic',     'motor_encoders')
        self.declare_parameter('pwm_debug_topic',   'motor_pwm_debug')

        # ------- Loop rate ------ #
        self.declare_parameter('control_rate',      100.0)   # Hz
        # Watchdog: zero PWM if no /motor_targets arrives in this window.
        self.declare_parameter('cmd_timeout',         0.5)   # s

        # ------- Per-motor PI gains ------- #
        # The nominal linear-region slope of the PWM-vs-rate curve is
        # ~10 ticks/s per PWM unit (i.e. PWM 1500 -> ~7800-9000
        # ticks/s for our motors). Inverse: each (tick/s) of error
        # wants ~0.1 PWM to correct in proportional-only control.
        # Slightly conservative starting values -- raise if response
        # is sluggish, lower if oscillation appears.
        for i in range(N_MOTORS):
            self.declare_parameter(f'kp_m{i+1}', 0.08)
            self.declare_parameter(f'ki_m{i+1}', 0.30)
        # Anti-windup: clamp integral term's PWM contribution.
        self.declare_parameter('anti_windup_pwm',     200.0)

        # ------- Encoder sign correction (per motor) ------- #
        # Quad-MD's encoder direction depends on physical mounting.
        # Our reference robot has all four reversed; flip per-motor
        # if your wheels read backwards.
        for i in range(N_MOTORS):
            self.declare_parameter(f'enc_sign_m{i+1}', -1)

        # ------- Resolve params ------- #
        self.i2c_bus  = int(self.get_parameter('i2c_bus').value)
        self.i2c_addr = int(self.get_parameter('i2c_addr').value)
        self.control_rate  = float(self.get_parameter('control_rate').value)
        self.cmd_timeout   = float(self.get_parameter('cmd_timeout').value)
        self.kp = [float(self.get_parameter(f'kp_m{i+1}').value) for i in range(N_MOTORS)]
        self.ki = [float(self.get_parameter(f'ki_m{i+1}').value) for i in range(N_MOTORS)]
        self.anti_windup_pwm = float(self.get_parameter('anti_windup_pwm').value)
        self.enc_sign = [int(self.get_parameter(f'enc_sign_m{i+1}').value) for i in range(N_MOTORS)]

        targets_topic   = str(self.get_parameter('targets_topic').value)
        encoder_topic   = str(self.get_parameter('encoder_topic').value)
        pwm_debug_topic = str(self.get_parameter('pwm_debug_topic').value)

        # ------- Hardware open ------- #
        self.get_logger().info(
            f'Opening I2C bus {self.i2c_bus}, addr 0x{self.i2c_addr:02x} ...'
        )
        try:
            self.driver = MotorDriver(bus_id=self.i2c_bus, addr=self.i2c_addr)
            # Belt-and-braces: stop motors at startup in case the board
            # held a previous PWM in its register from a crashed launch.
            self.driver.stop()
        except Exception as exc:
            self.get_logger().error(
                f'Could not open I2C bus {self.i2c_bus}: {exc}. '
                f'Check (a) the bus number, (b) that you are in the i2c group '
                f'(`groups | grep i2c`), and (c) `i2cdetect -y {self.i2c_bus}` '
                f'shows the board at 0x{self.i2c_addr:02x}.'
            )
            raise

        # ------- ROS I/O ------- #
        # /motor_targets uses default RELIABLE QoS so commands aren't
        # silently dropped. control_node publishes at the same rate
        # we run, so the queue depth is small.
        self._target_lock = threading.Lock()
        self._target: List[float] = [0.0] * N_MOTORS
        self._last_target_time = 0.0  # wall time of latest /motor_targets

        self.create_subscription(
            Float32MultiArray, targets_topic, self._on_targets, 10,
        )
        # /motor_encoders -> odometry_node uses default RELIABLE QoS
        # (depth=10). Don't use qos_profile_sensor_data here -- that's
        # BEST_EFFORT and creates a QoS mismatch with the default
        # subscriber. Messages are small (16 bytes) and we want every
        # tick, so reliable is fine even at 100 Hz.
        self._enc_pub = self.create_publisher(
            Int32MultiArray, encoder_topic, 10,
        )
        # /motor_pwm_debug is for human introspection. BEST_EFFORT is
        # fine; consumers (rqt_plot, ros2 topic echo) opt in.
        self._pwm_dbg_pub = self.create_publisher(
            Int16MultiArray, pwm_debug_topic, qos_profile_sensor_data,
        )

        # ------- Controller state ------- #
        self._integrator: List[float] = [0.0] * N_MOTORS  # PWM contribution
        # Last wall time of a successful encoder read; used to compute
        # measured ticks/s. None means we haven't read once yet.
        self._last_read_time: Optional[float] = None

        # ------- Timer ------- #
        self.create_timer(1.0 / self.control_rate, self._tick)

        self.get_logger().info(
            f'driver_node up. Subscribes "{targets_topic}" (Float32MultiArray[4], '
            f'ticks/s); publishes "{encoder_topic}" (sign-corrected) and '
            f'"{pwm_debug_topic}" at {self.control_rate:.0f} Hz. '
            f'Watchdog: {self.cmd_timeout:.2f} s.'
        )

    # ------------------------------------------------------------------ #
    # Subscriber                                                          #
    # ------------------------------------------------------------------ #

    def _on_targets(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < N_MOTORS:
            self.get_logger().warn(
                f'/motor_targets has {len(msg.data)} values; need {N_MOTORS}. '
                f'Ignoring.', throttle_duration_sec=2.0,
            )
            return
        with self._target_lock:
            for i in range(N_MOTORS):
                self._target[i] = float(msg.data[i])
            self._last_target_time = time.time()

    # ------------------------------------------------------------------ #
    # 100 Hz control loop                                                 #
    # ------------------------------------------------------------------ #

    def _tick(self) -> None:
        # 1. Read encoders (this is the dt-defining transaction).
        try:
            raw = self.driver.read_10_encoder()
        except Exception as exc:
            self.get_logger().warn(
                f'I2C encoder read failed: {exc}',
                throttle_duration_sec=2.0,
            )
            return
        now = time.time()
        if self._last_read_time is None:
            dt = 1.0 / self.control_rate     # bootstrap with nominal
        else:
            dt = max(1e-4, now - self._last_read_time)
        self._last_read_time = now

        # Apply per-motor sign correction. From here on, "delta_corr[i]"
        # is the tick delta in the direction the robot kinematics
        # expects (positive = wheel rolls forward).
        delta_corr = [self.enc_sign[i] * raw[i] for i in range(N_MOTORS)]
        measured_rate = [d / dt for d in delta_corr]   # ticks/s

        # 2. Snapshot targets + check watchdog.
        with self._target_lock:
            target = list(self._target)
            last_target_time = self._last_target_time

        watchdog_active = (
            last_target_time > 0.0
            and (now - last_target_time) > self.cmd_timeout
        )
        if watchdog_active:
            target = [0.0] * N_MOTORS

        # 3. Per-wheel PI + feedforward → PWM.
        pwm_out: List[int] = [0] * N_MOTORS
        for i in range(N_MOTORS):
            t_i = target[i]
            if abs(t_i) < MIN_TICKS_PER_SEC:
                # Below controllable floor; deassert and reset.
                self._integrator[i] = 0.0
                pwm_out[i] = 0
                continue
            # Feedforward seeds at the steady-state PWM for the
            # commanded rate (signed).
            ff = float(pwm_for_velocity(i, t_i))
            # Closed-loop correction.
            error = t_i - measured_rate[i]
            self._integrator[i] += self.ki[i] * error * dt
            # Anti-windup: clamp the integral term's contribution.
            if self._integrator[i] >  self.anti_windup_pwm:
                self._integrator[i] =  self.anti_windup_pwm
            if self._integrator[i] < -self.anti_windup_pwm:
                self._integrator[i] = -self.anti_windup_pwm
            correction = self.kp[i] * error + self._integrator[i]
            pwm = ff + correction
            # Final clamp.
            if pwm >  PWM_MAX: pwm =  PWM_MAX
            if pwm < -PWM_MAX: pwm = -PWM_MAX
            pwm_out[i] = int(round(pwm))

        # 4. Send PWM (single I2C transaction).
        try:
            self.driver.control_pwm(*pwm_out)
        except Exception as exc:
            self.get_logger().warn(
                f'I2C PWM write failed: {exc}',
                throttle_duration_sec=2.0,
            )
            # Don't return -- still publish the encoder readout below.

        # 5. Publish.
        enc_msg = Int32MultiArray()
        enc_msg.data = delta_corr
        self._enc_pub.publish(enc_msg)

        pwm_msg = Int16MultiArray()
        pwm_msg.data = pwm_out
        self._pwm_dbg_pub.publish(pwm_msg)

    # ------------------------------------------------------------------ #

    def destroy_node(self):
        try:
            self.driver.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DriverNode()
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
