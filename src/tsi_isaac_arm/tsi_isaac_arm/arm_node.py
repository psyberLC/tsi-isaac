#!/usr/bin/env python3
"""
tsi_isaac_arm.arm_node
=====================

Keyboard teleoperation for the Waveshare RoArm-M2-S 4-DOF arm mounted on
the Isaac Manual mobile manipulator. Talks to the arm's on-board ESP32
over USB serial (default /dev/ttyUSB0) using newline-terminated JSON
commands.

Independent of the base's I2C motor bus, so it coexists with the
control/driver nodes without any coordination.

Based on the Waveshare documentation:
  - RoArm-M2-S Python UART Communication  (115200 baud, DTR/RTS off,
    newline-terminated JSON)
  - RoArm-M2-S JSON Command Meaning       (command type codes / payloads)
  - RoArm-M2-S Robotic Arm Control        (angle-ctrl vs. coord-ctrl)

Two control modes are exposed:
  * Cartesian   -> CMD_XYZT_DIRECT_CTRL  (T:1041)
                   non-blocking; ideal for continuous keyboard step updates
  * Joint/angle -> CMD_JOINT_CTRL        (T:102, radians)

Published topics:
  arm/tx_command  (std_msgs/String)  every JSON line sent to the arm
  arm/rx_feedback (std_msgs/String)  every JSON line coming back
"""

import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import JointState

try:
    import serial
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "pyserial is required. Install with: pip install pyserial"
    ) from exc


# --------------------------------------------------------------------------- #
# JSON command helpers                                                        #
# --------------------------------------------------------------------------- #

# Command type codes from RoArm-M2-S JSON Command Meaning
CMD_JOINT_CTRL        = 102   # angle (rad) control of all joints
CMD_MOVE_INIT         = 100   # go to power-on / home pose
CMD_SERVO_RAD_FEEDBACK = 105  # query pose feedback
CMD_LED_CTRL          = 114   # on-arm LED (led: 0..255)
CMD_TORQUE            = 210   # cmd: 0 = release, 1 = lock
CMD_XYZT_DIRECT_CTRL  = 1041  # non-blocking XYZ + tool angle

# Joint index convention (matches Waveshare serial_ctrl ROS2 example)
J_BASE, J_SHOULDER, J_ELBOW, J_HAND = 0, 1, 2, 3

# Safe-ish home pose (radians).  Matches the "all joints centred, clamp
# slightly open" state the arm assumes after CMD_MOVE_INIT.
HOME_JOINTS_RAD = [0.0, 0.0, 1.5708, 3.1416]

# "Mapping home" pose -- the canonical arm pose for SLAM. The camera
# is mounted on the wrist and points UP at joint-zero; this pose
# rotates the FIRST revolute joint (J_BASE in firmware, which the
# URDF calls "arm_shoulder_joint" per the RoArm spec naming) so the
# camera points forward instead. The other joints stay near
# CMD_MOVE_INIT's defaults to keep the wrist out of the depth frame.
#
# Indices match the firmware: [J_BASE, J_SHOULDER, J_ELBOW, J_HAND].
# Keep these values in lockstep with the `zeros` block of
# tsi_isaac_description/config/joint_states.yaml -- the URDF needs
# the same numbers or the camera_link TF will be wrong.
HOME_MAPPING_RAD = [1.5708, 0.0, 0.0, 0.0]

# Mapping-home pose in FIRMWARE FEEDBACK convention.
#
# HOME_MAPPING_RAD above is the pose we *command* (CMD_JOINT_CTRL).
# The RoArm firmware's joint-feedback report (T:1051 b/s/e/t) does
# NOT use the same zero references as the joint command, so the
# angles that come BACK when the arm is at mapping-home are not the
# same numbers we sent. Measured on-robot with the arm parked at
# mapping-home, the T:1051 feedback reads:
#     b ~= 0.006   s ~= 0.009   e ~= 1.597   t ~= 3.140
# (t rests near pi, consistent with the +pi gripper offset applied
# elsewhere when converting feedback -> URDF angles.)
#
# _update_mapping_home() compares live feedback against THIS table,
# not HOME_MAPPING_RAD -- comparing raw feedback against the command
# convention is what made the depth gate never open. Order is the
# firmware feedback order [b, s, e, t].
HOME_MAPPING_FEEDBACK_RAD = [0.006, 0.009, 1.597, 3.140]


# URDF joint names, in firmware index order [BASE, SHOULDER, ELBOW,
# HAND]. These MUST match the <joint name="..."> entries in
# tsi_isaac_description/urdf/tsi_isaac.urdf -- robot_state_publisher
# keys the TF chain on them. The RoArm-M2-S spec names the first
# revolute joint "shoulder" even though it's mechanically the base
# rotation, so the mapping looks offset-by-one but is correct.
URDF_JOINT_NAMES = [
    'arm_shoulder_joint',   # firmware b (base)
    'arm_elbow_joint',      # firmware s (shoulder)
    'arm_wrist_joint',      # firmware e (elbow)
    'arm_gripper_joint',    # firmware t (EoAT / hand)
]

# The firmware's EoAT/hand angle `t` sits around 3.1416 rad at the
# rest pose; the URDF's arm_gripper_joint is zeroed at the same
# physical position. The Waveshare ROS2 example bridges this with a
# +pi offset when commanding (hand = a[3] + pi); going the other
# way (feedback -> URDF) we subtract pi.
GRIPPER_FIRMWARE_OFFSET_RAD = math.pi

# --------------------------------------------------------------------- #
# Mapping-home detection                                                 #
# --------------------------------------------------------------------- #
# The camera is on the arm wrist. RTAB-Map should only ingest depth
# while the arm is parked in the mapping-home pose -- once the arm
# moves to grab something, the camera points at the floor / the
# object / the gripper itself and would flood the SLAM map with
# garbage geometry. arm_node publishes a Bool on /arm/at_mapping_home
# that a depth-gate node uses to pass or block depth frames.
#
# "At home" = every joint within HOME_MAPPING_TOL_RAD of
# HOME_MAPPING_RAD. A short debounce (HOME_DEBOUNCE_SEC) prevents the
# flag chattering at the tolerance boundary as joint feedback jitters:
# the arm must hold the home pose continuously for that long before
# the flag flips true, and must be clearly away for that long before
# it flips false.
HOME_MAPPING_TOL_RAD = 0.10     # ~5.7 deg per-joint tolerance
HOME_DEBOUNCE_SEC    = 0.5      # hold time before the flag flips


# Cartesian home (mm, from the docs' default "{x:235,y:0,z:234,t:0}" example).
# Note: the docs' t:0 is a bogus default -- the mechanical clamp range is
# [1.08, 3.14] rad and 0 is outside it. We use 3.1416 here so the home
# tool angle matches HOME_JOINTS_RAD[3] and passes _enforce_envelope
# without being clamped on the very first XYZT command.
HOME_XYZT_MM = [235.0, 0.0, 234.0, 3.1416]


# --------------------------------------------------------------------------- #
# Cross-platform single-key reader (POSIX implementation)                     #
# --------------------------------------------------------------------------- #

class KeyReader:
    """Non-blocking single-character keyboard reader for Unix terminals."""

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.old_attr = termios.tcgetattr(self.fd)

    def __enter__(self):
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_attr)

    def get_key(self, timeout: float = 0.05) -> str:
        """Return the next key pressed, or '' if timeout elapsed."""
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if not r:
            return ''
        ch = os.read(self.fd, 1).decode(errors='ignore')
        # Handle escape sequences (arrow keys send ESC [ A/B/C/D)
        if ch == '\x1b':
            seq = ''
            while True:
                r2, _, _ = select.select([sys.stdin], [], [], 0.01)
                if not r2:
                    break
                seq += os.read(self.fd, 1).decode(errors='ignore')
                if len(seq) >= 2:
                    break
            return '\x1b' + seq
        return ch


# --------------------------------------------------------------------------- #
# Key bindings                                                                #
# --------------------------------------------------------------------------- #

HELP_TEXT = """
============================================================
 Isaac Manual -- arm teleop  (RoArm-M2-S, ROS 2 Humble)
------------------------------------------------------------
 Mode toggle:
   m         switch between CARTESIAN <-> JOINT mode

 Cartesian mode  (CMD_XYZT_DIRECT_CTRL, T:1041):
   w / s     +X  / -X         (forward / back)
   a / d     +Y  / -Y         (left / right)
   q / e     +Z  / -Z         (up / down)
   r / f     +T  / -T         (tool / clamp angle, rad)

 Joint mode  (CMD_JOINT_CTRL, T:102, radians):
   1 / 2     base      -/+
   3 / 4     shoulder  -/+
   5 / 6     elbow     -/+
   7 / 8     hand      -/+

 Shared:
   h         go to home pose     (CMD_MOVE_INIT, T:100)
   t         toggle torque lock  (CMD_TORQUE, T:210)
   l         toggle on-arm LED   (CMD_LED_CTRL, T:114)
   p         query feedback      (CMD_SERVO_RAD_FEEDBACK, T:105)
   [ / ]     decrease / increase step size
   SPACE     stop / hold current pose
   ?         show this help
   Ctrl-C    quit
============================================================
"""


# --------------------------------------------------------------------------- #
# Node                                                                        #
# --------------------------------------------------------------------------- #

class RoArmKeyboardTeleop(Node):

    def __init__(self):
        super().__init__('tsi_isaac_arm')

        # Parameters
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('cart_step_mm', 10.0)    # per key press
        self.declare_parameter('tool_step_rad', 0.1)
        self.declare_parameter('joint_step_rad', 0.05)  # per discrete tap
        # Per-tick step for a HELD joint button, applied at
        # hold_tick_hz. Separate from joint_step_rad (which stays
        # small for fine discrete taps). 0.20 rad at 20 Hz = 4.0
        # rad/s, a comfortable continuous joint speed.
        self.declare_parameter('joint_hold_step_rad', 0.20)
        self.declare_parameter('spd', 0)                # 0 = max speed
        self.declare_parameter('acc', 10)
        # When False (default): stay quiet. Print only a one-line "ready"
        # banner at startup, the help screen when the user presses '?',
        # and any error messages. When True: print the full help banner
        # at startup and keep a live status line updated on every key.
        self.declare_parameter('debug', False)

        # ---- Workspace & singularity avoidance (Cartesian mode) ----
        # These approximate the safe operating envelope. They fail safe:
        # a commanded target that would exit the envelope is clipped back
        # in, the arm is never asked to reach into a known singularity.
        # r    = sqrt((x - shoulder_x)^2 + (y - shoulder_y)^2 + (z - shoulder_z)^2)
        # xy   = sqrt(x^2 + y^2)   (horizontal distance from the base axis)
        self.declare_parameter('shoulder_x_mm',   0.0)
        self.declare_parameter('shoulder_y_mm',   0.0)
        self.declare_parameter('shoulder_z_mm', 125.0)   # approx shoulder height
        self.declare_parameter('reach_max_mm',  480.0)   # ~500 mm datasheet, w/ margin
        self.declare_parameter('reach_min_mm',  100.0)   # avoid fully folded pose
        self.declare_parameter('xy_min_mm',      60.0)   # avoid base-axis singularity
        self.declare_parameter('z_min_mm',       40.0)   # don't slam the chassis

        # ---- Joint limits (radians) ----
        # _clamp_joint enforces these on every joint command, so they
        # bound both the per-joint web controls and any other joint
        # command. A command outside the range is clipped back in.
        #
        # SINGULARITY GUARD: there is a kinematic singularity where
        # the wrist rises up and back until the wrist and shoulder
        # axes align; reaching it makes the firmware IK demand a
        # violent joint velocity, and the arm jerks, faults, and goes
        # limp -- which can damage the servo. shoulder_max_rad and
        # elbow_max_rad are therefore set conservatively inside the
        # arm's mechanical range so the singular configuration is not
        # reachable through normal operation. They are a conservative
        # safe envelope, not a computed singular surface.
        #
        # These limits are read once at startup. To change them, edit
        # the value here (or override in the params YAML) and restart
        # the node -- a live `ros2 param set` is not picked up.
        self.declare_parameter('base_min_rad',     -3.14)
        self.declare_parameter('base_max_rad',      3.14)
        self.declare_parameter('shoulder_min_rad', -1.57)
        self.declare_parameter('shoulder_max_rad',  0.90)   # singularity guard
        self.declare_parameter('elbow_min_rad',    -1.10)
        self.declare_parameter('elbow_max_rad',     2.20)   # singularity guard
        self.declare_parameter('hand_min_rad',      1.08)   # clamp fully open
        self.declare_parameter('hand_max_rad',      3.14)   # clamp fully closed

        # ---- Tool / clamp angle limit (used in Cartesian mode as 't') ----
        # Same range as hand_min/max by default; keeps the tool axis
        # inside the clamp-EoAT mechanical envelope.
        self.declare_parameter('tool_min_rad',      1.08)
        self.declare_parameter('tool_max_rad',      3.14)

        # ---- Continuous-hold motion (driven by web UI button-hold) ----
        # When a `hold:<axis><sign>` command arrives, the arm nudges
        # continuously at hold_tick_hz rate until a `hold:stop` arrives.
        # This keeps motion smooth because the firmware is always chasing
        # a moving target, rather than reaching discrete setpoints and
        # stopping between them. Rate and step scale together via speed.
        self.declare_parameter('hold_tick_hz',     20.0)
        self.declare_parameter('speed',             1.0)    # 0.1-2.0 multiplier
        # Joint-feedback poll rate (Hz). arm_node sends a T:105 query
        # this often and publishes the parsed angles on /joint_states
        # so robot_state_publisher can keep the arm's TF live (the
        # camera is on the wrist; the TF must track arm motion or
        # SLAM projects depth from a stale camera pose). 30 Hz is
        # smooth but heavy on the 115200-baud serial link, which is
        # shared with motion commands; drop to 10 if you see jerky
        # teleop or malformed-JSON warnings. Set 0 to disable
        # feedback entirely (TF then falls back to joint_states.yaml
        # static defaults).
        self.declare_parameter('joint_feedback_hz', 30.0)

        self.port     = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.cart_step   = float(self.get_parameter('cart_step_mm').value)
        self.tool_step   = float(self.get_parameter('tool_step_rad').value)
        self.joint_step  = float(self.get_parameter('joint_step_rad').value)
        self.joint_hold_step = float(
            self.get_parameter('joint_hold_step_rad').value)
        self.spd = int(self.get_parameter('spd').value)
        self.acc = int(self.get_parameter('acc').value)
        self.debug = bool(self.get_parameter('debug').value)

        # Envelope
        self.shoulder = (
            float(self.get_parameter('shoulder_x_mm').value),
            float(self.get_parameter('shoulder_y_mm').value),
            float(self.get_parameter('shoulder_z_mm').value),
        )
        self.reach_max = float(self.get_parameter('reach_max_mm').value)
        self.reach_min = float(self.get_parameter('reach_min_mm').value)
        self.xy_min    = float(self.get_parameter('xy_min_mm').value)
        self.z_min     = float(self.get_parameter('z_min_mm').value)

        # Joint limits (indexed by J_BASE .. J_HAND)
        self.joint_limits = [
            (float(self.get_parameter('base_min_rad').value),
             float(self.get_parameter('base_max_rad').value)),
            (float(self.get_parameter('shoulder_min_rad').value),
             float(self.get_parameter('shoulder_max_rad').value)),
            (float(self.get_parameter('elbow_min_rad').value),
             float(self.get_parameter('elbow_max_rad').value)),
            (float(self.get_parameter('hand_min_rad').value),
             float(self.get_parameter('hand_max_rad').value)),
        ]
        self.tool_min = float(self.get_parameter('tool_min_rad').value)
        self.tool_max = float(self.get_parameter('tool_max_rad').value)

        # State
        self.mode = 'cartesian'              # 'cartesian' | 'joint'
        self.xyzt = list(HOME_XYZT_MM)       # current XYZT setpoint
        self.joints = list(HOME_JOINTS_RAD)  # current joint setpoint (rad)
        # Latest raw firmware joint feedback [b,s,e,t]; None until the
        # first T:1051 reply arrives. The joint-nudge path syncs from
        # this so a per-joint move starts from the arm's true pose.
        self._fb_joints = None
        self.torque_on = True
        self.led_on = False

        # Bring the home pose inside the envelope. The firmware's default
        # "{t:0}" example sits outside the clamp EoAT range, so without
        # this the first user keypress would silently shift the tool
        # angle from 0 into [tool_min, tool_max].
        self.xyzt = self._enforce_envelope(self.xyzt)
        self.joints = [
            self._clamp_joint(i, self.joints[i]) for i in range(4)
        ]

        # ROS I/O (for logging / external taps)
        self.tx_pub = self.create_publisher(String, 'arm/tx_command', 10)
        self.rx_pub = self.create_publisher(String, 'arm/rx_feedback', 10)

        # Remote-command subscriber. Accepts a small vocabulary of String
        # messages so other frontends (web UI, joystick node) can drive
        # the arm without needing to duplicate the JSON protocol.
        # See _on_cmd() for the supported commands.
        self.create_subscription(String, 'arm/cmd', self._on_cmd, 10)

        # Continuous-hold motion state. `hold_axis` is one of
        # 'x','y','z','t', or None when nothing is held. `hold_sign` is
        # +1 or -1. The timer below ticks at hold_tick_hz and, if a hold
        # is active, nudges xyzt one step per tick. Protects the arm
        # from jerk-stop-jerk motion when the web UI sends discrete
        # button-down/up events instead of a continuous stream.
        self.hold_axis: str = None
        self.hold_sign: float = 0.0
        # Joint-hold state -- the same press-and-hold mechanism for the
        # per-joint controls. `hold_joint` is a joint index (0..3) or
        # None. Cartesian hold and joint hold are mutually exclusive:
        # starting one clears the other, and hold:stop clears both.
        self.hold_joint = None
        self.hold_joint_sign: float = 0.0
        self.speed = float(self.get_parameter('speed').value)
        self.speed = max(0.1, min(2.0, self.speed))
        self._hold_tick_hz = float(self.get_parameter('hold_tick_hz').value)
        self.create_timer(1.0 / self._hold_tick_hz, self._hold_tick)

        # Joint-state publishing. robot_state_publisher (in
        # tsi_isaac_description) consumes the merged /joint_states to
        # compute the live arm TF chain. We publish on a DEDICATED
        # topic, /arm/joint_states, NOT /joint_states directly:
        # joint_state_publisher publishes its merged output on
        # /joint_states and lists /arm/joint_states in its
        # source_list. Publishing the arm angles straight onto
        # /joint_states would make joint_state_publisher hear its own
        # output topic back (two publishers + a self-subscribe),
        # which risks a feedback loop and double-publishing. The
        # dedicated topic keeps the data flow one-directional:
        #   arm_node -> /arm/joint_states -> joint_state_publisher
        #            -> /joint_states -> robot_state_publisher
        #
        # We publish from the RX-parser thread (when a T:1051 feedback
        # line lands), not from a timer -- the timer only sends the
        # *query*. That keeps publish latency to one serial round-trip.
        self.joint_pub = self.create_publisher(
            JointState, 'arm/joint_states', 10)
        self._joint_feedback_hz = float(
            self.get_parameter('joint_feedback_hz').value)
        if self._joint_feedback_hz > 0.0:
            self.create_timer(
                1.0 / self._joint_feedback_hz, self._poll_joint_feedback)

        # /arm/at_mapping_home -- Bool, latched so a late-joining
        # subscriber (the depth-gate node) immediately learns the
        # current state. Computed from joint feedback with a debounce
        # (see _update_mapping_home). FAIL-SAFE: starts false, so
        # before the first feedback arrives -- including the few
        # seconds at boot while the arm is auto-driving INTO the home
        # pose -- depth is gated OFF and no garbage enters the map.
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        _home_qos = QoSProfile(depth=1)
        _home_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.at_home_pub = self.create_publisher(
            Bool, 'arm/at_mapping_home', _home_qos)
        self._at_home = False           # current debounced state
        self._home_candidate = False    # what raw feedback last said
        self._home_since = None         # monotonic time candidate held
        # Publish the initial false right away so the gate starts closed.
        self.at_home_pub.publish(Bool(data=False))

        # Serial link
        if self.debug:
            self.get_logger().info(
                f'Opening serial port {self.port} @ {self.baudrate} baud ...'
            )
        try:
            self.ser = serial.Serial(
                self.port,
                baudrate=self.baudrate,
                timeout=0.1,
                dsrdtr=None,
            )
            self.ser.setRTS(False)
            self.ser.setDTR(False)
        except serial.SerialException as exc:
            # Always report this - it's fatal.
            self.get_logger().error(f'Could not open serial port: {exc}')
            raise

        # Background thread that drains arm feedback
        # Serial-write lock. Without this, concurrent writers — the
        # keyboard loop, the /arm/cmd subscriber (which fires on the
        # rclpy executor thread), and any future feedback-driven writes
        # — can interleave bytes on the UART. The arm firmware's JSON
        # parser doesn't handle that gracefully; partial lines cause
        # dropped or malformed commands which manifest as jerky motion
        # when web teleop is used.
        self._ser_lock = threading.Lock()

        # Motion-command rate limit for the /arm/cmd subscriber. Bursts
        # get dropped rather than queued; see _on_cmd for the rationale.
        # 80 ms = 12.5 Hz, which matches the web UI's 100 ms repeat tick
        # with margin for network jitter. If you tighten this further,
        # the firmware starts to queue commands it can't physically
        # execute fast enough, which shows up as overshoot on release.
        self._last_motion_cmd_t = 0.0
        self._motion_cmd_min_interval = 0.08

        self._rx_stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

        # Greet the user. Only print the banner when stdin looks
        # like a real terminal -- under `ros2 launch` it isn't, and
        # the print would clutter the launch output.
        if sys.stdin.isatty():
            if self.debug:
                print(HELP_TEXT)
                self._print_status()
            else:
                print("tsi_isaac arm node ready.  Press '?' for help, "
                      "Ctrl-C to quit.")

    # --------------------------------------------------------------------- #
    # Continuous-hold tick                                                  #
    # --------------------------------------------------------------------- #

    def _hold_tick(self) -> None:
        """Called at hold_tick_hz. Nudges either the Cartesian xyzt
        setpoint or a single joint, depending on which hold is active.
        Cartesian and joint holds are mutually exclusive.
        """
        # --- Cartesian hold ---
        if self.hold_axis is not None and self.hold_sign != 0.0:
            axis = self.hold_axis
            base_step = self.tool_step if axis == 't' else self.cart_step
            step = base_step * self.speed
            delta = {'x': 0.0, 'y': 0.0, 'z': 0.0, 't': 0.0}
            delta[axis] = self.hold_sign * step
            candidate = [
                self.xyzt[0] + delta['x'],
                self.xyzt[1] + delta['y'],
                self.xyzt[2] + delta['z'],
                self.xyzt[3] + delta['t'],
            ]
            projected = self._enforce_envelope(candidate)
            if self._xyzt_close_enough(projected, self.xyzt):
                # At the workspace limit. Don't spam the servo with
                # no-op commands; just hold position until release.
                return
            self.xyzt = projected
            self.send_cartesian()
            return

        # --- Joint hold ---
        # Same press-and-hold feel as Cartesian, for the per-joint
        # controls. Each tick nudges one joint by joint_step (scaled
        # by speed), clamped to the joint's configured limits. When
        # the joint reaches its clamp the nudge becomes a no-op and
        # we stop re-sending, so the servo isn't driven into the
        # limit continuously.
        if self.hold_joint is not None and self.hold_joint_sign != 0.0:
            idx = self.hold_joint
            # Sync from live feedback so a hold that starts after
            # Cartesian driving moves only the held joint (same
            # reasoning as the one-shot joint: path).
            if self._fb_joints is not None:
                self.joints = list(self._fb_joints)
            step = self.joint_hold_step * self.speed
            target = self.joints[idx] + self.hold_joint_sign * step
            clamped = self._clamp_joint(idx, target)
            if abs(clamped - self.joints[idx]) < 1e-6:
                # Joint is at its limit -- hold position, don't spam.
                return
            self.joints[idx] = clamped
            self.send_joints()
            return

    # --------------------------------------------------------------------- #
    # Serial I/O                                                            #
    # --------------------------------------------------------------------- #

    def _send(self, payload: dict) -> None:
        """Serialise *payload* to JSON and push one line down the UART.

        Guarded by self._ser_lock so concurrent writers (keyboard thread,
        /arm/cmd subscriber thread) don't interleave bytes mid-line.
        """
        line = json.dumps(payload, separators=(',', ':')) + '\n'
        try:
            with self._ser_lock:
                self.ser.write(line.encode('utf-8'))
        except serial.SerialException as exc:
            self.get_logger().error(f'Serial write failed: {exc}')
            return
        msg = String()
        msg.data = line.strip()
        self.tx_pub.publish(msg)

    def _rx_loop(self) -> None:
        """Background: read lines coming back from the arm and republish."""
        buf = b''
        while not self._rx_stop.is_set():
            try:
                chunk = self.ser.read(64)
            except serial.SerialException:
                break
            except (TypeError, OSError):
                # Some pyserial versions transiently hit self.fd is None
                # during DTR/RTS toggles (which reset the ESP32 on the
                # other side). Wait briefly and try again rather than
                # killing the thread.
                if self._rx_stop.wait(0.05):
                    break
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                try:
                    text = line.decode('utf-8', errors='ignore').strip()
                except Exception:
                    continue
                if not text:
                    continue
                msg = String()
                msg.data = text
                self.rx_pub.publish(msg)
                # If this line is a joint-feedback frame, parse it and
                # publish /joint_states. Cheap pre-check before the
                # full JSON parse: a feedback frame contains the four
                # joint keys.
                if '"b"' in text and '"s"' in text and '"e"' in text:
                    self._try_publish_joint_state(text)

    def _try_publish_joint_state(self, text: str) -> None:
        """Parse a T:1051 feedback line and publish /arm/joint_states.

        The RoArm CMD_SERVO_RAD_FEEDBACK reply looks like:
            {"T":1051,"x":..,"y":..,"z":..,"b":-0.01,"s":0.04,
             "e":1.59,"t":3.13,"torB":44,...}
        b/s/e/t are base/shoulder/elbow/EoAT angles in radians.

        We map them onto the URDF joint names and publish. The EoAT
        angle `t` is offset by +pi from the URDF's arm_gripper_joint
        zero, so we subtract pi (mirror of the Waveshare ROS2
        example, which adds pi when commanding).

        Malformed or non-feedback lines are silently ignored -- the
        arm also emits status/echo lines that contain b/s/e by
        coincidence is unlikely but a bad parse must never crash the
        RX thread.
        """
        try:
            obj = json.loads(text)
        except (json.JSONDecodeError, ValueError):
            return
        # Must have all four joint angles as numbers.
        try:
            b = float(obj['b'])
            s = float(obj['s'])
            e = float(obj['e'])
            t = float(obj['t'])
        except (KeyError, TypeError, ValueError):
            return

        # Store the latest raw firmware joint feedback [b,s,e,t]. The
        # joint-nudge command path (joint:base+ etc.) syncs its
        # setpoint from this before nudging, so a per-joint move
        # after the user has been driving in Cartesian mode starts
        # from where the arm ACTUALLY is -- not from a stale
        # self.joints vector, which would jerk every other joint.
        self._fb_joints = (b, s, e, t)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(URDF_JOINT_NAMES)
        js.position = [
            b,                                  # arm_shoulder_joint
            s,                                  # arm_elbow_joint
            e,                                  # arm_wrist_joint
            t - GRIPPER_FIRMWARE_OFFSET_RAD,    # arm_gripper_joint
        ]
        try:
            self.joint_pub.publish(js)
        except Exception:
            # Publishing can raise during shutdown when the context
            # is already torn down; don't let it kill the RX thread.
            pass

        # Update the mapping-home flag from the same feedback. b/s/e/t
        # are in firmware feedback order, matching the
        # HOME_MAPPING_FEEDBACK_RAD table.
        self._update_mapping_home((b, s, e, t))

    @staticmethod
    def _angle_close(a: float, b: float) -> bool:
        """True if angles a and b are within HOME_MAPPING_TOL_RAD,
        comparing by SHORTEST angular distance so the wrap at +-pi
        is handled (the hand joint rests near pi and could be
        reported as either +pi or -pi)."""
        d = (a - b + math.pi) % (2.0 * math.pi) - math.pi
        return abs(d) <= HOME_MAPPING_TOL_RAD

    def _update_mapping_home(self, bset) -> None:
        """Debounced update of /arm/at_mapping_home from joint feedback.

        bset = (b, s, e, t) raw firmware joint angles, same order as
        HOME_MAPPING_FEEDBACK_RAD. The arm is considered AT
        mapping-home when every joint is within HOME_MAPPING_TOL_RAD
        of its measured-feedback home value. (We compare against the
        FEEDBACK table, not the command-convention HOME_MAPPING_RAD --
        the firmware reports back different numbers than it is
        commanded with.) To avoid the flag chattering at the
        tolerance boundary, the raw condition must hold continuously
        for HOME_DEBOUNCE_SEC before the published flag flips.
        """
        raw_home = all(
            self._angle_close(bset[i], HOME_MAPPING_FEEDBACK_RAD[i])
            for i in range(4)
        )
        now = time.monotonic()
        # Reset the hold timer whenever the raw condition changes.
        if raw_home != self._home_candidate:
            self._home_candidate = raw_home
            self._home_since = now
            return
        if self._home_since is None:
            self._home_since = now
            return
        # Raw condition has been stable; has it held long enough?
        if (now - self._home_since) >= HOME_DEBOUNCE_SEC:
            if raw_home != self._at_home:
                self._at_home = raw_home
                try:
                    self.at_home_pub.publish(Bool(data=self._at_home))
                except Exception:
                    pass
                self.get_logger().info(
                    f'arm at_mapping_home -> {self._at_home} '
                    f'(depth {"flowing to" if self._at_home else "gated from"} '
                    f'SLAM)'
                )

    # --------------------------------------------------------------------- #
    # High-level commands                                                   #
    # --------------------------------------------------------------------- #

    def send_cartesian(self) -> None:
        """Issue the current XYZT setpoint via CMD_XYZT_DIRECT_CTRL (T:1041).

        This command is explicitly non-blocking in the firmware, which makes
        it the right tool for continuous keyboard updates (the docs warn
        against large single-shot jumps, so we move in small steps).
        """
        x, y, z, t = self.xyzt
        self._send({
            'T': CMD_XYZT_DIRECT_CTRL,
            'x': round(x, 2),
            'y': round(y, 2),
            'z': round(z, 2),
            't': round(t, 4),
        })

    def send_joints(self) -> None:
        """Issue current joint setpoint via CMD_JOINT_CTRL (T:102, radians)."""
        b, s, e, h = self.joints
        self._send({
            'T':        CMD_JOINT_CTRL,
            'base':     round(b, 4),
            'shoulder': round(s, 4),
            'elbow':    round(e, 4),
            'hand':     round(h, 4),
            'spd':      self.spd,
            'acc':      self.acc,
        })

    def go_home(self) -> None:
        self._send({'T': CMD_MOVE_INIT})
        self.xyzt   = self._enforce_envelope(list(HOME_XYZT_MM))
        self.joints = [
            self._clamp_joint(i, HOME_JOINTS_RAD[i]) for i in range(4)
        ]

    def go_mapping_home(self) -> None:
        """Send the arm to HOME_MAPPING_RAD via CMD_JOINT_CTRL.

        This is the pose tsi_isaac_description's URDF claims via
        joint_state_publisher. With the real arm at this pose and
        the URDF's joint_state defaults matching it, the
        camera_link TF is geometrically correct -- a prerequisite
        for SLAM and Nav2.

        Unlike `home`, which uses CMD_MOVE_INIT (firmware-internal
        pose), this issues an explicit T:102 with the URDF-aligned
        angles so the two stay in sync.
        """
        self.joints = [
            self._clamp_joint(i, HOME_MAPPING_RAD[i]) for i in range(4)
        ]
        self.send_joints()

    def request_feedback(self) -> None:
        self._send({'T': CMD_SERVO_RAD_FEEDBACK})

    def _poll_joint_feedback(self) -> None:
        """Timer callback: ask the arm for a joint-angle feedback frame.

        The reply (a T:1051 JSON line) is handled asynchronously by
        the RX-parser thread, which publishes /joint_states. We only
        send the query here. Sending is cheap (~25 bytes); the reply
        is what costs bandwidth, so joint_feedback_hz governs both
        directions of traffic.
        """
        self.request_feedback()

    def toggle_torque(self) -> None:
        self.torque_on = not self.torque_on
        self._send({'T': CMD_TORQUE, 'cmd': 1 if self.torque_on else 0})

    def toggle_led(self) -> None:
        self.led_on = not self.led_on
        self._send({'T': CMD_LED_CTRL, 'led': 255 if self.led_on else 0})

    # --------------------------------------------------------------------- #
    # Remote command interface (arm/cmd subscriber)                         #
    # --------------------------------------------------------------------- #

    def _on_cmd(self, msg: String) -> None:
        """Translate a String command into the right arm action.

        Supported vocabulary (case-insensitive):
          home               -> CMD_MOVE_INIT
          mapping_home       -> URDF-aligned pose for SLAM
                                (CMD_JOINT_CTRL, T:102, see HOME_MAPPING_RAD)
          torque_on | lock   -> CMD_TORQUE cmd=1
          torque_off | free  -> CMD_TORQUE cmd=0
          led_on | led_off   -> CMD_LED_CTRL
          feedback           -> CMD_SERVO_RAD_FEEDBACK
          cart:<axis><sign>  -> one step in Cartesian mode (e.g. "cart:x+")
                                axes: x y z t   signs: + -
          joint:<name><sign> -> one step in Joint mode (e.g. "joint:base+")
                                names: base shoulder elbow hand  signs: + -
          grip:open | grip:close -> shortcuts for hand joint
        """
        cmd = msg.data.strip().lower()
        if not cmd:
            return

        # Rate-limit discrete motion pulses (cart:, joint:, grip:).
        # One-shot verbs (home, torque, led, feedback, hold:, speed:)
        # bypass this. Note: hold:<axis><sign> is NOT rate-limited —
        # it just sets a flag; the internal tick does the motion.
        motion_pulse = (
            (cmd.startswith('cart:') and len(cmd) == 7)
            or cmd.startswith('joint:')
            or cmd.startswith('grip:')
        )
        if motion_pulse:
            now = time.monotonic()
            if (now - self._last_motion_cmd_t) < self._motion_cmd_min_interval:
                return
            self._last_motion_cmd_t = now

        # Simple verbs
        if cmd == 'home':
            self.go_home()
            return
        if cmd in ('mapping_home', 'map_home'):
            self.go_mapping_home()
            return
        if cmd in ('torque_on', 'lock'):
            if not self.torque_on:
                self.toggle_torque()
            return
        if cmd in ('torque_off', 'free'):
            if self.torque_on:
                self.toggle_torque()
            return
        if cmd == 'led_on':
            if not self.led_on:
                self.toggle_led()
            return
        if cmd == 'led_off':
            if self.led_on:
                self.toggle_led()
            return
        if cmd == 'feedback':
            self.request_feedback()
            return

        # Cartesian nudge: "cart:x+", "cart:z-"
        if cmd.startswith('cart:') and len(cmd) == 7:
            axis = cmd[5]
            sign_char = cmd[6]
            if axis not in 'xyzt' or sign_char not in '+-':
                return
            sign = 1.0 if sign_char == '+' else -1.0
            step = self.tool_step if axis == 't' else self.cart_step
            delta = {'x': 0.0, 'y': 0.0, 'z': 0.0, 't': 0.0}
            delta[axis] = sign * step
            candidate = [
                self.xyzt[0] + delta['x'],
                self.xyzt[1] + delta['y'],
                self.xyzt[2] + delta['z'],
                self.xyzt[3] + delta['t'],
            ]
            projected = self._enforce_envelope(candidate)
            # Skip the send if the envelope clamped the move to nothing.
            # This happens when the user is holding a button at the limit
            # of the workspace (e.g. cart:t+ with the clamp fully closed):
            # without this check, we'd keep firing the same at-limit XYZT
            # command at ~4 Hz and the servo would push against the end
            # stop continuously, heating up and drawing current for nothing.
            if self._xyzt_close_enough(projected, self.xyzt):
                return
            self.xyzt = projected
            self.send_cartesian()
            return

        # Joint nudge: "joint:base+", "joint:shoulder-"
        if cmd.startswith('joint:'):
            body = cmd[6:]
            if not body or body[-1] not in '+-':
                return
            name = body[:-1]
            sign = 1.0 if body[-1] == '+' else -1.0
            name_to_idx = {
                'base': J_BASE, 'shoulder': J_SHOULDER,
                'elbow': J_ELBOW, 'hand': J_HAND,
            }
            if name not in name_to_idx:
                return
            idx = name_to_idx[name]
            # Sync the setpoint from the arm's ACTUAL pose before
            # nudging. send_joints() commands all four joints from
            # self.joints; if the user has been driving in Cartesian
            # mode self.joints is stale, and without this sync the
            # other three joints would jerk to stale values. Using
            # live feedback makes a per-joint nudge a true
            # single-joint move from where the arm really is.
            if self._fb_joints is not None:
                self.joints = list(self._fb_joints)
            self.joints[idx] = self._clamp_joint(
                idx, self.joints[idx] + sign * self.joint_step,
            )
            self.send_joints()
            return

        # Gripper shortcuts.
        # We route these through the Cartesian XYZT state rather than
        # issuing a joint command. Two reasons:
        #   (a) On the RoArm-M2-S the clamp IS the `t` component of the
        #       XYZT pose, so setting t and resending preserves x/y/z.
        #   (b) A T:102 joint command would also move base/shoulder/elbow
        #       to whatever self.joints holds, which may be stale if the
        #       user has been driving in Cartesian mode. That bug made
        #       grip:close snap the whole arm back to its home pose.
        if cmd == 'grip:open':
            # Grip open drives the clamp to the open extreme (tool_min).
            # Which numeric end is "open" depends on the specific clamp
            # unit; swap tool_min_rad/tool_max_rad in YAML if the polarity
            # is inverted. Skip the send if we're already open — stops
            # the servo from being driven into the end stop when the user
            # taps the button with the clamp already open.
            target = list(self.xyzt)
            target[3] = self.tool_min
            projected = self._enforce_envelope(target)
            if self._xyzt_close_enough(projected, self.xyzt):
                return
            self.xyzt = projected
            self.send_cartesian()
            return
        if cmd == 'grip:close':
            target = list(self.xyzt)
            target[3] = self.tool_max
            projected = self._enforce_envelope(target)
            if self._xyzt_close_enough(projected, self.xyzt):
                return
            self.xyzt = projected
            self.send_cartesian()
            return

        # Continuous hold: the web UI press-and-hold path.
        # On button-down the UI sends "hold:x+" / "hold:t-" for
        # Cartesian, or "hold:joint:shoulder+" for a joint. On release
        # it sends "hold:stop". While held, the internal _hold_tick
        # timer nudges smoothly at hold_tick_hz. This avoids the
        # discrete send-wait-send stutter that press-to-step produces.
        if cmd == 'hold:stop':
            # Clear BOTH hold kinds -- a release should always stop
            # all held motion regardless of which was active.
            self.hold_axis = None
            self.hold_sign = 0.0
            self.hold_joint = None
            self.hold_joint_sign = 0.0
            return
        if cmd.startswith('hold:joint:'):
            # hold:joint:<name><sign>, e.g. "hold:joint:shoulder+"
            body = cmd[len('hold:joint:'):]
            if not body or body[-1] not in '+-':
                return
            name = body[:-1]
            name_to_idx = {
                'base': J_BASE, 'shoulder': J_SHOULDER,
                'elbow': J_ELBOW, 'hand': J_HAND,
            }
            if name not in name_to_idx:
                return
            # Starting a joint hold cancels any Cartesian hold.
            self.hold_axis = None
            self.hold_sign = 0.0
            self.hold_joint = name_to_idx[name]
            self.hold_joint_sign = 1.0 if body[-1] == '+' else -1.0
            return
        if cmd.startswith('hold:') and len(cmd) == 7:
            axis = cmd[5]
            sign_char = cmd[6]
            if axis not in 'xyzt' or sign_char not in '+-':
                return
            # Starting a Cartesian hold cancels any joint hold.
            self.hold_joint = None
            self.hold_joint_sign = 0.0
            self.hold_axis = axis
            self.hold_sign = 1.0 if sign_char == '+' else -1.0
            return

        # Speed multiplier: "speed:0.5" .. "speed:2.0".
        # Scales all held Cartesian motion (not discrete cart: nudges,
        # whose speed is controlled by cart_step_mm directly).
        if cmd.startswith('speed:'):
            try:
                v = float(cmd[6:])
            except ValueError:
                return
            self.speed = max(0.1, min(2.0, v))
            return

        # Unknown commands are silently dropped; we don't want the web UI
        # pinging logs on every typo.

    # --------------------------------------------------------------------- #
    # Limits / safety                                                       #
    # --------------------------------------------------------------------- #

    @staticmethod
    def _clamp(v: float, lo: float, hi: float) -> float:
        # Accept lo/hi in either order so that config files can express
        # mechanical limits with any polarity. This matters for the
        # clamp EoAT: some units have `tool_min < tool_max` with 1.08 as
        # "open", others have the polarity reversed and we want the YAML
        # operator to be able to express that by swapping the two values.
        if lo > hi:
            lo, hi = hi, lo
        return lo if v < lo else hi if v > hi else v

    @staticmethod
    def _xyzt_close_enough(a, b) -> bool:
        """Return True when two XYZT poses are effectively equal after
        rounding to the resolution we actually send to the firmware.

        X/Y/Z are sent rounded to 2 decimal places of mm (= 10 microns).
        t is sent rounded to 4 decimal places of radians (= 6 millideg).
        Comparing at exactly that resolution means we skip the send iff
        the firmware would receive a bit-identical command.
        """
        return (
            round(a[0], 2) == round(b[0], 2)
            and round(a[1], 2) == round(b[1], 2)
            and round(a[2], 2) == round(b[2], 2)
            and round(a[3], 4) == round(b[3], 4)
        )

    def _enforce_envelope(self, xyzt):
        """Project an XYZT target into the safe Cartesian envelope.

        Does the following, in order:
          1. Clamp the tool angle into the mechanical range.
          2. If the horizontal distance (x,y) from the base axis is too
             small, push the target radially outward so the arm never has
             to cross the singular vertical line through the base.
          3. Clamp the shoulder->EoAT distance into [reach_min, reach_max]
             so the arm doesn't try to reach past its workspace or fold
             into itself. Clamping is done by scaling the offset vector
             from the shoulder, which preserves direction.
          4. Clamp z so the EoAT can't dive below the chassis.

        Returns the adjusted [x, y, z, t]. Mutates nothing.
        """
        x, y, z, t = xyzt

        # 1. Tool angle -- hardware limit.
        t = self._clamp(t, self.tool_min, self.tool_max)

        # 2. Keep-out cylinder around the base axis.
        xy_r = math.hypot(x, y)
        if xy_r < self.xy_min:
            if xy_r < 1e-6:
                # On the axis exactly -- push along +x, arbitrary but stable.
                x, y = self.xy_min, 0.0
            else:
                scale = self.xy_min / xy_r
                x *= scale
                y *= scale

        # 3. Reach clamp (distance from shoulder).
        sx, sy, sz = self.shoulder
        ox, oy, oz = x - sx, y - sy, z - sz
        rho = math.sqrt(ox*ox + oy*oy + oz*oz)
        if rho > self.reach_max:
            s = self.reach_max / rho
            x = sx + ox * s
            y = sy + oy * s
            z = sz + oz * s
        elif 0.0 < rho < self.reach_min:
            s = self.reach_min / rho
            x = sx + ox * s
            y = sy + oy * s
            z = sz + oz * s
        # (rho == 0 -- target sits at the shoulder; leave as-is, reach_min
        #  will bite on the very next keypress.)

        # 4. Z floor.
        z = max(z, self.z_min)

        return [x, y, z, t]

    def _clamp_joint(self, idx: int, val: float) -> float:
        lo, hi = self.joint_limits[idx]
        return self._clamp(val, lo, hi)

    # --------------------------------------------------------------------- #
    # Key handling                                                          #
    # --------------------------------------------------------------------- #

    def _print_status(self) -> None:
        if not self.debug:
            return
        if self.mode == 'cartesian':
            x, y, z, t = self.xyzt
            extra = (f'XYZT=[{x:7.1f} {y:7.1f} {z:7.1f} {t:+.3f}]  '
                     f'step={self.cart_step:.1f}mm / {self.tool_step:.2f}rad')
        else:
            b, s, e, h = self.joints
            extra = (f'J=[{b:+.3f} {s:+.3f} {e:+.3f} {h:+.3f}]  '
                     f'step={self.joint_step:.3f}rad')
        torque = 'ON ' if self.torque_on else 'OFF'
        sys.stdout.write(
            f'\r[{self.mode:9s}] torque:{torque}  {extra}        '
        )
        sys.stdout.flush()

    def handle_key(self, key: str) -> bool:
        """Dispatch one key. Returns False when the user asks to quit."""
        if not key:
            return True

        # ----- universal ------------------------------------------------- #
        if key in ('\x03',):          # Ctrl-C
            return False
        if key == '?':
            print(HELP_TEXT)
            return True
        if key == 'm':
            self.mode = 'joint' if self.mode == 'cartesian' else 'cartesian'
        elif key == 'h':
            self.go_home()
            # CMD_MOVE_INIT already drives the arm; no follow-up setpoint needed.
        elif key == 't':
            self.toggle_torque()
        elif key == 'l':
            self.toggle_led()
        elif key == 'p':
            self.request_feedback()
        elif key == ' ':
            # Resend current setpoint == hold
            self.send_joints() if self.mode == 'joint' else self.send_cartesian()
        elif key == '[':
            if self.mode == 'cartesian':
                self.cart_step = max(1.0, self.cart_step * 0.5)
            else:
                self.joint_step = max(0.005, self.joint_step * 0.5)
        elif key == ']':
            if self.mode == 'cartesian':
                self.cart_step = min(100.0, self.cart_step * 2.0)
            else:
                self.joint_step = min(0.5, self.joint_step * 2.0)

        # ----- cartesian mode ------------------------------------------- #
        elif self.mode == 'cartesian':
            dx = dy = dz = dt = 0.0
            if   key == 'w': dx = +self.cart_step
            elif key == 's': dx = -self.cart_step
            elif key == 'a': dy = +self.cart_step
            elif key == 'd': dy = -self.cart_step
            elif key == 'q': dz = +self.cart_step
            elif key == 'e': dz = -self.cart_step
            elif key == 'r': dt = +self.tool_step
            elif key == 'f': dt = -self.tool_step
            if any((dx, dy, dz, dt)):
                candidate = [
                    self.xyzt[0] + dx,
                    self.xyzt[1] + dy,
                    self.xyzt[2] + dz,
                    self.xyzt[3] + dt,
                ]
                self.xyzt = self._enforce_envelope(candidate)
                self.send_cartesian()

        # ----- joint mode ----------------------------------------------- #
        elif self.mode == 'joint':
            j_map = {
                '1': (J_BASE,     -1),
                '2': (J_BASE,     +1),
                '3': (J_SHOULDER, -1),
                '4': (J_SHOULDER, +1),
                '5': (J_ELBOW,    -1),
                '6': (J_ELBOW,    +1),
                '7': (J_HAND,     -1),
                '8': (J_HAND,     +1),
            }
            if key in j_map:
                idx, sign = j_map[key]
                self.joints[idx] = self._clamp_joint(
                    idx, self.joints[idx] + sign * self.joint_step,
                )
                self.send_joints()

        self._print_status()
        return True

    # --------------------------------------------------------------------- #
    # Shutdown                                                              #
    # --------------------------------------------------------------------- #

    def shutdown(self) -> None:
        self._rx_stop.set()
        try:
            self.ser.close()
        except Exception:
            pass


# --------------------------------------------------------------------------- #
# main                                                                        #
# --------------------------------------------------------------------------- #

def main(args=None):
    rclpy.init(args=args)
    node = RoArmKeyboardTeleop()

    # When stdin isn't a TTY -- this is the case under `ros2 launch`,
    # under systemd, when piped, etc. -- the interactive keyboard
    # reader (KeyReader) errors out with "Inappropriate ioctl for
    # device" because tty.setcbreak/termios.tcgetattr need a real
    # terminal. In that case, just spin: /arm/cmd and the launch's
    # other ROS interfaces still drive the arm.
    interactive = sys.stdin.isatty()
    if not interactive:
        node.get_logger().info(
            'stdin is not a TTY; running headless. Drive the arm via '
            '/arm/cmd (std_msgs/String) -- see web UI or:\n'
            '   ros2 topic pub --once /arm/cmd std_msgs/msg/String '
            "'{data: \"home\"}'"
        )
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return

    print("tsi_isaac arm node: keyboard mode active.")

    # Spin ROS in a background thread so the main thread owns the keyboard.
    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True
    )
    spin_thread.start()

    try:
        with KeyReader() as kr:
            running = True
            while running and rclpy.ok():
                key = kr.get_key(timeout=0.05)
                if key:
                    running = node.handle_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        # Tidy the trailing status bar line — but only if it existed.
        if getattr(node, 'debug', False):
            print()
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
