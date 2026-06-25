#!/usr/bin/env python3
"""
tsi_isaac_web.web_node
=====================

HTTP + WebSocket + MJPEG server for phone-based teleop of the Isaac
Manual mobile manipulator, plus a Nav2 map view and tap-to-set goal
entry. Reachable from a phone on the same Wi-Fi AP as the robot.

Endpoints:
  GET /                     The UI (static HTML, embedded JS).
  WS  /ws                   WebSocket carrying control messages:
                              {"t":"twist",      "vx":..,"vy":..,"wz":..}
                              {"t":"arm",        "cmd":"home"}
                              {"t":"base_speed", "value":1.0}
                              {"t":"goal",       "x":1.5,"y":-0.5,"yaw":0.0}
                              {"t":"cancel_goal"}
  GET /stream?view=color    MJPEG stream of /camera/color
  GET /stream?view=depth    MJPEG stream of /camera/depth (auto-colorized
                            if the camera publishes 16UC1 raw depth)
  GET /map.png              Latest occupancy grid as PNG (free=white,
                            occupied=black, unknown=grey). One-shot.
  GET /map_meta             JSON: {res, origin_x, origin_y, w, h, stamp}
                            (so the UI can map canvas pixels to map metres
                            and overlay the robot pose).

Publishes:
  /cmd_vel                  geometry_msgs/Twist
  /arm/cmd                  std_msgs/String
  /base/speed               std_msgs/Float32
  /goal_pose                geometry_msgs/PoseStamped (Nav2 default)

Subscribes:
  /camera/color             sensor_msgs/Image  (bgr8 / rgb8)
  /camera/depth             sensor_msgs/Image  (16UC1 raw OR rgb8/bgr8 colorized)
  /map                      nav_msgs/OccupancyGrid (TRANSIENT_LOCAL latched)
  /map                      nav_msgs/OccupancyGrid (SLAM grid for the map view)
  TF map->base_link         robot pose for the map-view marker

Architecture:
  ROS 2 spinning on a background thread, aiohttp on the main thread's
  asyncio loop. Image callbacks JPEG-encode into a latest-frame slot;
  MJPEG endpoints await the next slot event and shovel bytes to
  connected clients. Control messages from the WebSocket call into
  thread-safe ROS publishers. Map and odom updates are pushed over the
  WebSocket as small JSON envelopes so the UI can re-render without
  polling.

Note on QoS:
  Image subscriptions use SENSOR_DATA QoS (BEST_EFFORT) to match what
  camera_node publishes. Map subscription uses TRANSIENT_LOCAL +
  RELIABLE to match how slam_toolbox / map_server latch the map.
  Without the right QoS, no messages flow.
"""

import asyncio
import json
import math
import os
import threading
import time
from collections import deque
from typing import Deque, Optional, Set

import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
)
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Image
from nav_msgs.msg import OccupancyGrid
# rcl_interfaces/Log is what /rosout publishes. Levels are encoded
# as ints: DEBUG=10, INFO=20, WARN=30, ERROR=40, FATAL=50.
from rcl_interfaces.msg import Log
# Trigger service is used by rtabmap's /reset endpoint to wipe the
# map's database in place (no node restart needed).
from std_srvs.srv import Empty as EmptySrv
# TF lookup: the robot marker on the map view must be drawn in the
# `map` frame, not `odom`. RTAB-Map's map<->odom correction (and
# especially a Clear-Map reset) means odom and map diverge; reading
# /odom directly draws the robot in the wrong place after a reset.
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

try:
    import numpy as np
except ImportError as exc:  # pragma: no cover
    raise SystemExit("numpy required") from exc

try:
    import cv2
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "OpenCV required for JPEG encoding. "
        "Install with: sudo apt install python3-opencv"
    ) from exc

try:
    from aiohttp import web
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "aiohttp required. Install with: sudo apt install python3-aiohttp"
    ) from exc


HTML_FILE = os.path.join(os.path.dirname(__file__), 'web', 'index.html')


class _LatestFrame:
    """Holds the most recent encoded JPEG for one stream.

    Single-slot (no queue) so clients get the freshest frame and can
    fall behind without memory growth. asyncio.Event is set every time
    a new frame lands; readers clear it before awaiting.
    """
    def __init__(self):
        self._bytes: Optional[bytes] = None
        self._event = asyncio.Event()
        self._lock = threading.Lock()

    def set(self, jpeg: bytes, loop: asyncio.AbstractEventLoop):
        with self._lock:
            self._bytes = jpeg
        # If the loop is mid-shutdown the call_soon_threadsafe will
        # raise RuntimeError. We don't want that error to escape into
        # the rclpy executor (which would terminate the spin thread).
        try:
            loop.call_soon_threadsafe(self._event.set)
        except RuntimeError:
            pass

    async def wait_next(self) -> bytes:
        self._event.clear()
        await self._event.wait()
        with self._lock:
            return self._bytes

    def peek(self) -> Optional[bytes]:
        with self._lock:
            return self._bytes


class WebTeleopNode(Node):

    def __init__(self, loop: asyncio.AbstractEventLoop):
        super().__init__('tsi_isaac_web')
        self._loop = loop

        # Parameters
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('vx_max', 0.25)
        self.declare_parameter('vy_max', 0.25)
        self.declare_parameter('wz_max', 0.75)
        self.declare_parameter('jpeg_quality', 75)
        # Range used to map raw 16UC1 depth (millimetres) into the
        # 0..255 range fed into the colormap. The L515 has a useful
        # range of about 0.25-9 m; 4 m clips off most of the noisy
        # far-field. Tune via YAML if your environment differs.
        self.declare_parameter('depth_clip_far_mm', 4000)

        self.host = str(self.get_parameter('host').value)
        self.port = int(self.get_parameter('port').value)
        self.vx_max = float(self.get_parameter('vx_max').value)
        self.vy_max = float(self.get_parameter('vy_max').value)
        self.wz_max = float(self.get_parameter('wz_max').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.depth_clip_far_mm = int(
            self.get_parameter('depth_clip_far_mm').value
        )

        # Publishers
        self.pub_twist      = self.create_publisher(Twist,        'cmd_vel',    10)
        self.pub_arm        = self.create_publisher(String,       'arm/cmd',    10)
        self.pub_base_speed = self.create_publisher(Float32,      'base/speed', 10)
        # Nav2 goal is sent to goal_bridge_node (NOT straight to
        # /goal_pose). goal_bridge holds the NavigateToPose action
        # client: it owns the goal handle, so STOP can genuinely
        # cancel the active goal (a /goal_pose-set goal is owned by
        # bt_navigator internally and cannot be cancelled by an
        # outside client -- which is why STOP used to fail). It also
        # gives goal_bridge the action RESULT, so a failed/unreachable
        # goal is reported back instead of looping silently.
        self.pub_goal       = self.create_publisher(PoseStamped,  'web/goal',  10)
        # Cancel-current-goal: publish std_msgs/Empty? Nav2 actually
        # cancels via action client. Simpler: re-publish a
        # PoseStamped equal to current robot pose, or use
        # geometry_msgs/Twist 0,0,0 to stop the base. We expose
        # /web/cancel_goal as a String pulse so a small bridge node
        # (or a future addition here) can map it to the action call.
        self.pub_cancel     = self.create_publisher(String,       'web/cancel_goal', 10)

        # Emergency-stop latch publisher. STOP publishes True here;
        # control_node then forces motor output to zero on its own
        # 50 Hz loop, unconditionally and independent of Nav2 -- so
        # the stop is reliable even when Nav2's controller is
        # CPU-saturated and slow to honour a goal cancel. Resume
        # publishes False. TRANSIENT_LOCAL (latched) so control_node
        # gets the current state even if it (re)subscribes late.
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        _estop_qos = QoSProfile(depth=1)
        _estop_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.pub_estop      = self.create_publisher(
            Bool, 'estop', _estop_qos)

        # STOP/Resume state machine, tracked so the UI can present
        # the right control:
        #   'idle'      -- no estop, normal operation
        #   'stopping'  -- estop asserted, Nav2 goal cancel in flight,
        #                  NOT yet confirmed terminal -> Resume blocked
        #   'stopped'   -- estop asserted AND goal confirmed terminal
        #                  -> Resume allowed
        # The 'stopping' -> 'stopped' transition happens ONLY on a
        # terminal status from goal_bridge (/web/nav_status). There is
        # deliberately no timeout that promotes it automatically: the
        # latch must never lift back into a live goal. If a cancel
        # does not take, pressing Resume re-sends it (see
        # publish_resume).
        self._estop_state = 'idle'

        # Camera subscribers — SENSOR_DATA QoS to match camera_node.
        self.color_frame = _LatestFrame()
        self.depth_frame = _LatestFrame()
        self.create_subscription(
            Image, 'camera/color', self._on_color, qos_profile_sensor_data,
        )
        self.create_subscription(
            Image, 'camera/depth', self._on_depth, qos_profile_sensor_data,
        )

        # Map subscriber. SLAM toolbox / nav2_map_server publishes /map
        # with TRANSIENT_LOCAL durability + RELIABLE reliability so that
        # late joiners (like this web node when the user reloads the
        # page, or new MJPEG-style consumers) get the latched copy. We
        # must match those settings or no map ever arrives.
        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._map_lock = threading.Lock()
        self._latest_map: Optional[OccupancyGrid] = None
        self._latest_map_png: Optional[bytes] = None
        self._latest_map_meta: Optional[dict] = None
        self.create_subscription(
            OccupancyGrid, 'map', self._on_map, map_qos,
        )

        # Robot-pose overlay on the map view.
        #
        # The marker MUST be drawn in the `map` frame -- the same
        # frame as RTAB-Map's occupancy grid. Reading /odom directly
        # draws the robot in the `odom` frame, which diverges from
        # `map` whenever RTAB-Map applies a SLAM correction, and
        # especially after a Clear-Map reset (map re-anchors, odom
        # keeps running). That divergence is exactly the "robot
        # arrow points a different way than the map populates" bug.
        #
        # Instead we look up map -> base_link from TF on a timer.
        # TF composes map -> odom -> base_link for us, so the marker
        # always matches the grid.
        self._odom_lock = threading.Lock()
        self._latest_pose: Optional[dict] = None  # {x, y, yaw} in map frame
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        # Poll TF at 15 Hz -- smooth enough for the marker, light on CPU.
        self.create_timer(1.0 / 15.0, self._poll_robot_pose)

        # /rosout subscriber for the UI's error console. The console
        # icon in the header lights up red when any unseen ERROR (or
        # FATAL) entry lands; clicking opens a slide-down panel.
        # WARN entries are kept too but suppressed unless the user
        # toggles "show warnings" inside the console. We keep a small
        # ring buffer here so a freshly-connected client can replay
        # the recent history rather than starting from blank.
        #
        # /rosout uses TRANSIENT_LOCAL durability so late joiners (us)
        # would receive the last 1000 entries on connect. We instead
        # use VOLATILE because (a) replaying historical entries
        # confuses the unread-error indicator on fresh page loads,
        # and (b) we have our own ring buffer for catch-up replay.
        rosout_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._log_lock = threading.Lock()
        self._log_buffer: Deque[dict] = deque(maxlen=200)
        # Filter own logs out of the broadcast to avoid feedback if
        # this node ever logs at WARN/ERROR level while broadcasting.
        self._own_node_name = self.get_name()
        self.create_subscription(
            Log, '/rosout', self._on_rosout, rosout_qos,
        )

        # Navigation status from goal_bridge_node. goal_bridge owns
        # the Nav2 action and reports terminal results here:
        # active / succeeded / failed / canceled. We surface 'failed'
        # (Nav2 gave up -- goal unreachable, recovery retries spent)
        # into the error console so the operator SEES the robot gave
        # up rather than wondering why it stopped.
        self.create_subscription(
            String, 'web/nav_status', self._on_nav_status, 10,
        )

        # rtabmap's /reset service wipes its database in place so we
        # can clear the map without restarting any node. The client
        # is created lazily on first use because the service may not
        # exist until rtabmap has fully configured.
        self._rtabmap_reset_client = None

        # WebSocket clients (broadcast target for map/odom updates).
        self._ws_clients: Set[web.WebSocketResponse] = set()
        self._ws_lock = threading.Lock()

        self.get_logger().info(
            f'web_node up. UI at http://<robot-ip>:{self.port}/'
        )

    # ------------------------------------------------------------------ #
    # Image pipeline
    # ------------------------------------------------------------------ #

    def _color_to_jpeg(self, msg: Image) -> Optional[bytes]:
        """Encode a color frame (bgr8 or rgb8) as JPEG."""
        if msg.encoding not in ('bgr8', 'rgb8'):
            self.get_logger().warn(
                f'Unexpected color encoding {msg.encoding!r}; skipping frame',
                throttle_duration_sec=5.0,
            )
            return None
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3,
            )
        except ValueError:
            return None
        if msg.encoding == 'rgb8':
            arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode(
            '.jpg', arr,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
        )
        return buf.tobytes() if ok else None

    def _depth_to_jpeg(self, msg: Image) -> Optional[bytes]:
        """Encode a depth frame as JPEG, handling both raw 16UC1 and
        already-colorized 3-channel formats.

        For 16UC1 (Z16 millimetres from camera_node depth_format=raw):
        clip to depth_clip_far_mm, normalize to uint8, run JET colormap,
        and zero out invalid pixels (depth=0 means "no return").

        For rgb8/bgr8 (camera_node depth_format=colorized): just convert
        to BGR if needed and JPEG-encode.
        """
        # Raw 16-bit depth path
        if msg.encoding == '16UC1':
            try:
                z = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    msg.height, msg.width,
                )
            except ValueError:
                return None
            far = max(1, self.depth_clip_far_mm)
            z_clip = np.clip(z, 0, far)
            # Map 0..far_mm into 0..255
            norm = (z_clip * (255.0 / far)).astype(np.uint8)
            bgr = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
            # Black for invalid pixels (no laser return)
            bgr[z == 0] = 0
            ok, buf = cv2.imencode(
                '.jpg', bgr,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
            )
            return buf.tobytes() if ok else None

        # 3-channel colorized depth path (jet/heatmap from camera_node)
        if msg.encoding in ('bgr8', 'rgb8'):
            try:
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 3,
                )
            except ValueError:
                return None
            if msg.encoding == 'rgb8':
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode(
                '.jpg', arr,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
            )
            return buf.tobytes() if ok else None

        # Mono16, 32FC1, etc: also handle as best-effort grayscale
        if msg.encoding in ('mono16', '16UC1'):
            # already handled above, fall through unreachable
            pass

        self.get_logger().warn(
            f'Unsupported depth encoding {msg.encoding!r}; skipping frame',
            throttle_duration_sec=5.0,
        )
        return None

    def _on_color(self, msg: Image):
        jpeg = self._color_to_jpeg(msg)
        if jpeg:
            self.color_frame.set(jpeg, self._loop)

    def _on_depth(self, msg: Image):
        jpeg = self._depth_to_jpeg(msg)
        if jpeg:
            self.depth_frame.set(jpeg, self._loop)

    # ------------------------------------------------------------------ #
    # Map and odom forwarding (Nav2)
    # ------------------------------------------------------------------ #

    def _on_map(self, msg: OccupancyGrid):
        """Render the latest OccupancyGrid into a PNG and broadcast a
        small "map_update" envelope to all connected WebSockets.

        The PNG is fetched on demand via /map.png; the WS envelope just
        carries the metadata (resolution, origin, w, h, stamp) so the UI
        canvas can lay it out and re-fetch the image. We don't push the
        full bitmap over WS -- maps can be MBs and the UI re-renders
        infrequently.
        """
        png = self._map_to_png(msg)
        meta = {
            'res': float(msg.info.resolution),
            'origin_x': float(msg.info.origin.position.x),
            'origin_y': float(msg.info.origin.position.y),
            'w': int(msg.info.width),
            'h': int(msg.info.height),
            # nav_msgs/MapMetaData.map_load_time is what we want, but
            # the header stamp is more reliable across SLAM backends.
            'stamp': float(msg.header.stamp.sec)
                     + float(msg.header.stamp.nanosec) * 1e-9,
        }
        with self._map_lock:
            self._latest_map = msg
            self._latest_map_png = png
            self._latest_map_meta = meta
        envelope = json.dumps(
            {'t': 'map_update', 'meta': meta},
            separators=(',', ':'),
        )
        self._safe_call_soon(self._broadcast_sync, envelope)

    def _map_to_png(self, msg: OccupancyGrid) -> Optional[bytes]:
        """Convert OccupancyGrid (-1 unknown, 0 free, 100 occupied) to
        PNG. Free=white, occupied=black, unknown=mid-grey (128). Image
        is laid out so y increases UP in map frame (we flip vertically
        before encoding -- canvas y increases DOWN).
        """
        try:
            data = np.asarray(msg.data, dtype=np.int16).reshape(
                msg.info.height, msg.info.width,
            )
        except ValueError:
            return None
        # Map values: -1 -> 128 (grey), 0 -> 255 (white), 100 -> 0 (black).
        img = np.full(data.shape, 128, dtype=np.uint8)
        img[data == 0]   = 255
        img[data >= 50]  = 0
        # Map frame: y increases up, image y increases down. Flip so the
        # PNG can be drawn directly on a canvas with no further work.
        img = np.flipud(img)
        ok, buf = cv2.imencode('.png', img)
        return buf.tobytes() if ok else None

    def _poll_robot_pose(self):
        """Timer callback: look up map -> base_link and broadcast it.

        Drawing the robot marker from this transform (rather than
        from /odom) keeps the marker in the SAME frame as the
        occupancy grid. The map view canvas is in the `map` frame;
        so must the robot be.

        If TF can't yet resolve map -> base_link (e.g. before SLAM
        has published map -> odom, or briefly after a Clear-Map
        reset), we just skip this tick -- the marker holds its last
        position rather than jumping to a bogus pose.
        """
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException,
                ExtrapolationException):
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        # Planar yaw from the quaternion (z-only is the dominant term
        # but we use the full formula for correctness).
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        pose = {'x': float(t.x), 'y': float(t.y), 'yaw': float(yaw)}
        with self._odom_lock:
            self._latest_pose = pose
        envelope = json.dumps(
            {'t': 'pose_update', 'pose': pose},
            separators=(',', ':'),
        )
        self._safe_call_soon(self._broadcast_sync, envelope)

    # ------------------------------------------------------------------ #
    # Broadcast helpers
    # ------------------------------------------------------------------ #

    def _safe_call_soon(self, fn, *args) -> None:
        """Schedule fn(*args) on the asyncio loop, swallowing
        RuntimeError that arises when the loop is closed (during
        shutdown). Without this guard, a single shutdown-time stale
        callback can take down the rclpy spin thread.
        """
        try:
            self._loop.call_soon_threadsafe(fn, *args)
        except RuntimeError:
            # Loop is closed -- we're shutting down.
            pass

    def _broadcast_sync(self, text: str):
        """Schedule a broadcast on the event loop (called from ROS thread)."""
        asyncio.ensure_future(self._broadcast(text))

    async def _broadcast(self, text: str):
        with self._ws_lock:
            clients = list(self._ws_clients)
        for ws in clients:
            try:
                await ws.send_str(text)
            except (ConnectionResetError, RuntimeError):
                with self._ws_lock:
                    self._ws_clients.discard(ws)

    def register_ws(self, ws: 'web.WebSocketResponse'):
        with self._ws_lock:
            self._ws_clients.add(ws)
        # Greet the new client with the last-known map metadata + pose
        # so the UI can render immediately on reconnect.
        envelopes = []
        with self._map_lock:
            if self._latest_map_meta is not None:
                envelopes.append(json.dumps(
                    {'t': 'map_update', 'meta': self._latest_map_meta},
                    separators=(',', ':'),
                ))
        with self._odom_lock:
            if self._latest_pose is not None:
                envelopes.append(json.dumps(
                    {'t': 'pose_update', 'pose': self._latest_pose},
                    separators=(',', ':'),
                ))
        for env in envelopes:
            try:
                asyncio.ensure_future(ws.send_str(env))
            except Exception:
                pass

    def unregister_ws(self, ws: 'web.WebSocketResponse'):
        with self._ws_lock:
            self._ws_clients.discard(ws)

    # ------------------------------------------------------------------ #
    # Publish helpers (called from aiohttp handlers)
    # ------------------------------------------------------------------ #

    def publish_twist(self, vx: float, vy: float, wz: float):
        vx = max(-1.0, min(1.0, float(vx)))
        vy = max(-1.0, min(1.0, float(vy)))
        wz = max(-1.0, min(1.0, float(wz)))
        t = Twist()
        t.linear.x  = vx * self.vx_max
        t.linear.y  = vy * self.vy_max
        t.angular.z = wz * self.wz_max
        self.pub_twist.publish(t)

    def publish_arm(self, cmd: str):
        msg = String(); msg.data = cmd
        self.pub_arm.publish(msg)

    def publish_base_speed(self, speed: float) -> None:
        """Forward a base-speed setting from the UI to control_node."""
        msg = Float32()
        msg.data = max(0.1, min(2.0, float(speed)))
        self.pub_base_speed.publish(msg)

    def publish_goal(self, x: float, y: float, yaw: float = 0.0,
                     frame_id: str = 'map') -> None:
        """Publish a Nav2 goal as PoseStamped on /web/goal.

        Coordinates are in metres in the named frame. Yaw is radians,
        Z-axis only (planar). goal_bridge_node receives this, sends it
        to Nav2 via the NavigateToPose action, and holds the goal
        handle so the goal can later be cancelled cleanly by STOP.
        """
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        # Z-only quaternion (planar mecanum).
        msg.pose.orientation.z = math.sin(0.5 * float(yaw))
        msg.pose.orientation.w = math.cos(0.5 * float(yaw))
        self.pub_goal.publish(msg)

    def publish_cancel_goal(self) -> None:
        """Pulse on /web/cancel_goal so a launch-side bridge (or a
        future addition here) can call NavigateToPose's cancel action.
        Keeps web_node free of action-client code.
        """
        msg = String(); msg.data = 'cancel'
        self.pub_cancel.publish(msg)

    def publish_emergency_stop(self) -> None:
        """EMERGENCY STOP: latch the motors at zero, then cancel Nav2.

        Two independent actions, in priority order:

          1. Publish /estop = True. control_node forces all motor
             targets to zero on its OWN 50 Hz loop, ignoring cmd_vel
             entirely. This is the stop -- it does not depend on Nav2
             being responsive, so it works even when controller_server
             is CPU-saturated and slow.

          2. Publish /web/cancel_goal so goal_bridge cancels the Nav2
             NavigateToPose goal. This may be slow under load; it does
             not matter for stopping (step 1 already did that). Its
             job is to make sure there is no live goal left to resume.

        The robot stays latched-stopped until the operator presses
        Resume. Resume is BLOCKED until goal_bridge confirms the goal
        reached a terminal state (via /web/nav_status) -- so the
        latch can never lift back into a still-active goal. State is
        tracked in self._estop_state: idle -> stopping -> stopped.
        """
        # 1. Latch the motors off -- the actual, Nav2-independent stop.
        self.pub_estop.publish(Bool(data=True))
        # 2. Ask Nav2 to cancel the goal so there is nothing to resume.
        self.publish_cancel_goal()
        # Enter 'stopping': estop is on, but the goal cancel is not yet
        # confirmed, so Resume is not allowed yet. The transition to
        # 'stopped' (Resume enabled) happens ONLY when goal_bridge
        # reports a terminal status on /web/nav_status -- there is no
        # auto-promote timeout. The latch must never lift back into a
        # live goal, so Resume waits for genuine confirmation. If the
        # cancel does not take, the operator presses Resume again,
        # which re-sends the cancel (see publish_resume).
        self._estop_state = 'stopping'
        self._broadcast_estop_state()
        self.get_logger().warn(
            'EMERGENCY STOP: /estop latched True; Nav2 goal cancel sent.')

    def publish_resume(self) -> None:
        """Resume from emergency stop.

        Resume NEVER lifts the latch on a guess. Two cases:

          * state 'stopped' -- goal_bridge has confirmed the Nav2
            goal is terminal. It is safe: lift /estop, go idle.

          * state 'stopping' -- the goal is not yet confirmed dead.
            We do NOT lift the latch (that would risk resuming into
            a live goal). Instead we RE-SEND the cancel and tell the
            operator to try Resume again. This is the recovery path
            when the first cancel did not take under load.
        """
        if self._estop_state == 'stopped':
            self.pub_estop.publish(Bool(data=False))
            self._estop_state = 'idle'
            self._broadcast_estop_state()
            self.get_logger().info('Resumed: /estop released.')
        elif self._estop_state == 'stopping':
            # Goal not confirmed dead -- re-send the cancel, keep the
            # latch on, keep Resume disabled. Operator retries.
            self.publish_cancel_goal()
            self.get_logger().warn(
                'Resume: Nav2 goal not yet confirmed cancelled -- cancel '
                're-sent, latch held. Press Resume again once the Nav '
                'status shows the goal cleared.')
        # state 'idle': nothing to do.

    def _broadcast_estop_state(self) -> None:
        """Push the current STOP/Resume state to web clients so the
        UI can show STOP, a disabled Resume, or an enabled Resume.
        """
        envelope = json.dumps(
            {'t': 'estop', 'state': self._estop_state},
            separators=(',', ':'),
        )
        self._safe_call_soon(self._broadcast_sync, envelope)

    def clear_map(self) -> None:
        """Wipe the live RTAB-Map database in place via /rtabmap/reset.

        The Trigger-like Empty service drops all stored nodes and
        starts a fresh map without restarting any node. The TF tree
        survives, so Nav2 keeps tracking the robot's odometry; only
        the SLAM map and any accumulated obstacles are gone.
        """
        if self._rtabmap_reset_client is None:
            self._rtabmap_reset_client = self.create_client(
                EmptySrv, '/rtabmap/reset')

        cli = self._rtabmap_reset_client
        if not cli.service_is_ready():
            # Don't block the WS handler waiting for a service that
            # might not exist; just log and bail. The UI keeps a
            # spinner state on the button until it sees a "log"
            # broadcast confirming success.
            self.get_logger().warning(
                'clear_map: /rtabmap/reset not available; is rtabmap up?')
            return

        req = EmptySrv.Request()
        # Fire-and-forget: rtabmap's reset returns Empty so we don't
        # need the response. Logging here surfaces in the UI console
        # as confirmation.
        cli.call_async(req)
        self.get_logger().info('clear_map: /rtabmap/reset called')

    # ------------------------------------------------------------------ #
    # /rosout subscriber: log capture for the UI's error console
    # ------------------------------------------------------------------ #

    # Subset of severity levels we care about. WARN+ get buffered and
    # Severity-level integer constants (rcl_interfaces/Log uses these
    # numeric values: DEBUG=10 INFO=20 WARN=30 ERROR=40 FATAL=50).
    # We compare against plain int literals rather than Log.WARN etc.
    # because in this rclpy build the Log.* class attributes and the
    # msg.level field can surface as `bytes`, and `int < bytes`
    # raises TypeError. Coercing to int and using literals is robust.
    _LEVEL_NAMES = {
        10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL',
    }
    _LEVEL_WARN = 30

    def _on_rosout(self, msg: Log):
        """Buffer WARN+ log entries and broadcast each to clients."""
        # msg.level may arrive as int or as a length-1 bytes; coerce.
        try:
            level = int.from_bytes(msg.level, 'little') \
                if isinstance(msg.level, (bytes, bytearray)) \
                else int(msg.level)
        except (TypeError, ValueError):
            return
        if level < self._LEVEL_WARN:
            return
        # Filter out our own warn/error logs to prevent loops if the
        # broadcast itself errors out (unlikely, but defensive).
        if msg.name == self._own_node_name:
            return
        entry = {
            'level': self._LEVEL_NAMES.get(level, str(level)),
            'level_n': level,
            # ROS Log time is sec.nanosec; collapse to ms since epoch
            # to make UI sorting trivial. Clock skew between bot and
            # phone is fine for display purposes.
            'ts_ms': int(msg.stamp.sec * 1000
                         + msg.stamp.nanosec // 1_000_000),
            'name': str(msg.name),
            'msg':  str(msg.msg),
        }
        with self._log_lock:
            self._log_buffer.append(entry)
        envelope = json.dumps(
            {'t': 'log', 'entry': entry}, separators=(',', ':'),
        )
        self._safe_call_soon(self._broadcast_sync, envelope)

    def _on_nav_status(self, msg: String) -> None:
        """Surface Nav2 navigation outcomes to the UI.

        goal_bridge publishes: active / succeeded / failed / canceled.
        A 'failed' means Nav2 exhausted its bounded recovery retries
        and gave up -- the goal is unreachable. We push that into the
        error console as a WARN-level entry so the operator sees it.
        'succeeded'/'canceled'/'active' are normal lifecycle and are
        also pushed (as INFO) so the UI can reflect navigation state;
        they don't trigger the console's unread indicator.
        """
        status = str(msg.data).strip().lower()
        text_map = {
            'active':    ('INFO',  'Navigation started.'),
            'succeeded': ('INFO',  'Navigation goal reached.'),
            'canceled':  ('INFO',  'Navigation goal canceled.'),
            'failed':    ('WARN',  'Navigation FAILED -- goal unreachable '
                                   '(Nav2 gave up after recovery retries).'),
        }
        level_name, text = text_map.get(
            status, ('INFO', f'Navigation status: {status}'))
        level_n = self._LEVEL_WARN if level_name == 'WARN' else 20  # INFO=20
        entry = {
            'level':   level_name,
            'level_n': level_n,
            'ts_ms':   int(time.time() * 1000),
            'name':    'navigation',
            'msg':     text,
        }
        with self._log_lock:
            self._log_buffer.append(entry)
        envelope = json.dumps(
            {'t': 'log', 'entry': entry}, separators=(',', ':'),
        )
        self._safe_call_soon(self._broadcast_sync, envelope)

        # If we are mid-emergency-stop, a terminal Nav2 status means
        # the goal is provably gone -- it is now safe to allow Resume.
        # 'canceled' is the expected outcome of STOP; 'failed' and
        # 'succeeded' are also terminal (no live goal), so any of them
        # promotes 'stopping' -> 'stopped'.
        if status in ('canceled', 'failed', 'succeeded') \
                and self._estop_state == 'stopping':
            self._estop_state = 'stopped'
            self._broadcast_estop_state()
            self.get_logger().info(
                'estop: Nav2 goal confirmed terminal -- Resume enabled.')

    def get_log_snapshot(self) -> list:
        """Return a copy of the recent-log ring buffer (for newly
        connected WS clients to replay)."""
        with self._log_lock:
            return list(self._log_buffer)


# ---------------------------------------------------------------------- #
# aiohttp handlers
# ---------------------------------------------------------------------- #

async def handle_index(request: web.Request) -> web.Response:
    try:
        with open(HTML_FILE, 'rb') as f:
            body = f.read()
    except OSError:
        return web.Response(
            status=500,
            text=f'UI file not found at {HTML_FILE}',
        )
    return web.Response(body=body, content_type='text/html')


async def handle_stream(request: web.Request) -> web.StreamResponse:
    node: WebTeleopNode = request.app['node']
    view = request.query.get('view', 'color').lower()
    slot = node.color_frame if view == 'color' else node.depth_frame

    boundary = 'tsi_isaac_mjpeg'
    response = web.StreamResponse(
        status=200,
        reason='OK',
        headers={
            'Content-Type':
                f'multipart/x-mixed-replace; boundary=--{boundary}',
            'Cache-Control': 'no-cache, no-store, must-revalidate',
            'Pragma': 'no-cache',
            'Expires': '0',
        },
    )
    await response.prepare(request)

    first = slot.peek()
    if first:
        await _write_part(response, boundary, first)

    try:
        while True:
            jpeg = await slot.wait_next()
            if jpeg is None:
                continue
            await _write_part(response, boundary, jpeg)
    except (asyncio.CancelledError, ConnectionResetError):
        pass
    return response


async def _write_part(resp: web.StreamResponse, boundary: str, jpeg: bytes):
    header = (
        f'--{boundary}\r\n'
        f'Content-Type: image/jpeg\r\n'
        f'Content-Length: {len(jpeg)}\r\n\r\n'
    ).encode('ascii')
    await resp.write(header)
    await resp.write(jpeg)
    await resp.write(b'\r\n')


async def handle_map_png(request: web.Request) -> web.Response:
    """Return the latest occupancy grid as a PNG. 404 until first map
    arrives; cache-busted via the query string from the UI to force
    refresh on each map_update WS message.
    """
    node: WebTeleopNode = request.app['node']
    with node._map_lock:
        png = node._latest_map_png
    if png is None:
        return web.Response(status=404, text='no map yet')
    return web.Response(
        body=png, content_type='image/png',
        headers={'Cache-Control': 'no-cache, no-store, must-revalidate'},
    )


async def handle_map_meta(request: web.Request) -> web.Response:
    """JSON metadata for the latest map (resolution, origin, w/h)."""
    node: WebTeleopNode = request.app['node']
    with node._map_lock:
        meta = node._latest_map_meta
    if meta is None:
        return web.json_response({'ok': False, 'reason': 'no map yet'},
                                 status=404)
    return web.json_response({'ok': True, 'meta': meta})


async def handle_ws(request: web.Request) -> web.WebSocketResponse:
    node: WebTeleopNode = request.app['node']
    ws = web.WebSocketResponse(heartbeat=10.0)
    await ws.prepare(request)
    node.register_ws(ws)

    # Send a 'hello' with server-side config knobs the UI needs.
    # Right now: depth_clip_far_mm so the depth legend's tick labels
    # match the in-frame palette range. Add more keys here as the UI
    # grows (e.g. arm speed limits, max velocities).
    try:
        await ws.send_str(json.dumps({
            't': 'hello',
            'depth_clip_far_mm': int(node.depth_clip_far_mm),
        }, separators=(',', ':')))
    except (ConnectionResetError, RuntimeError):
        pass

    # Replay the recent log ring buffer to the freshly-connected
    # client. Without this, the error console starts blank even if
    # something has already gone wrong this session.
    try:
        snapshot = node.get_log_snapshot()
        if snapshot:
            await ws.send_str(json.dumps(
                {'t': 'log_snapshot', 'entries': snapshot},
                separators=(',', ':'),
            ))
    except (ConnectionResetError, RuntimeError):
        pass

    # Send the current emergency-stop state too, so a client that
    # connects (or refreshes) while the robot is stopped shows the
    # correct STOP/Resume button instead of assuming 'idle'.
    try:
        await ws.send_str(json.dumps(
            {'t': 'estop', 'state': node._estop_state},
            separators=(',', ':'),
        ))
    except (ConnectionResetError, RuntimeError):
        pass

    try:
        async for msg in ws:
            if msg.type != web.WSMsgType.TEXT:
                continue
            try:
                payload = json.loads(msg.data)
            except json.JSONDecodeError:
                continue
            kind = payload.get('t')
            if kind == 'twist':
                node.publish_twist(
                    payload.get('vx', 0.0),
                    payload.get('vy', 0.0),
                    payload.get('wz', 0.0),
                )
            elif kind == 'arm':
                cmd = str(payload.get('cmd', '')).strip()
                if cmd:
                    node.publish_arm(cmd)
            elif kind == 'base_speed':
                # UI's base-speed slider. Passed directly to control_node
                # via /base/speed (Float32) which scales Twist commands.
                try:
                    node.publish_base_speed(float(payload.get('value', 1.0)))
                except (TypeError, ValueError):
                    pass
            elif kind == 'goal':
                # Tap-on-map goal pose. Coordinates are in metres in the
                # named frame (default 'map'). Yaw is optional; if the
                # UI sent dx/dy from a press-and-drag, the page will
                # convert that to a yaw before sending. We just trust
                # the pre-computed values here.
                try:
                    node.publish_goal(
                        float(payload.get('x', 0.0)),
                        float(payload.get('y', 0.0)),
                        float(payload.get('yaw', 0.0)),
                        str(payload.get('frame_id', 'map')),
                    )
                except (TypeError, ValueError):
                    pass
            elif kind == 'stop':
                # Big red STOP button: latch the motors at zero via
                # /estop (Nav2-independent, reliable even under load)
                # AND cancel the Nav2 goal. Robot stays stopped until
                # the operator presses Resume.
                node.publish_emergency_stop()
            elif kind == 'resume':
                # Resume button: lift the /estop latch. Only acts once
                # the Nav2 goal is confirmed terminal (state
                # 'stopped'); otherwise it is a no-op so the robot
                # cannot resume back into a still-active goal.
                node.publish_resume()
            elif kind == 'clear_map':
                # "Clear Map" button (replaces the old "Release" arm
                # torque-off, which was confusing here). Calls
                # /rtabmap/reset to wipe the SLAM database in place.
                node.clear_map()
            elif kind == 'cancel_goal':
                # Kept for backwards compatibility with any older
                # UI bundle. New UI sends 'stop' instead.
                node.publish_cancel_goal()
            # Silently ignore unknown message kinds.
    except (asyncio.CancelledError, ConnectionResetError):
        pass
    finally:
        node.unregister_ws(ws)
        # Stop the base when the socket closes, in case the user loses
        # connection with a joystick held.
        node.publish_twist(0.0, 0.0, 0.0)
    return ws


# ---------------------------------------------------------------------- #
# App wiring
# ---------------------------------------------------------------------- #

def build_app(node: WebTeleopNode) -> web.Application:
    app = web.Application()
    app['node'] = node
    app.router.add_get('/',         handle_index)
    app.router.add_get('/ws',       handle_ws)
    app.router.add_get('/stream',   handle_stream)
    app.router.add_get('/map.png',  handle_map_png)
    app.router.add_get('/map_meta', handle_map_meta)
    return app


def main(args=None):
    rclpy.init(args=args)

    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    node = WebTeleopNode(loop)

    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True,
    )
    spin_thread.start()

    app = build_app(node)
    runner = web.AppRunner(app)

    async def _serve():
        await runner.setup()
        site = web.TCPSite(runner, host=node.host, port=node.port)
        try:
            await site.start()
        except OSError as exc:
            # The most common cause is a previous web_node still
            # holding the port. Give the user a clear path out
            # rather than a five-frame asyncio traceback.
            node.get_logger().error(
                f'Could not bind {node.host}:{node.port} -- {exc}. '
                f'Likely cause: a previous launch is still running. '
                f'Try:\n'
                f'  pkill -f tsi_isaac\n'
                f'  sudo lsof -i :{node.port}\n'
                f'  sudo fuser -k {node.port}/tcp'
            )
            raise
        node.get_logger().info(
            f'Serving on http://{node.host}:{node.port}/'
        )
        while rclpy.ok():
            await asyncio.sleep(1.0)

    try:
        loop.run_until_complete(_serve())
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        loop.run_until_complete(runner.cleanup())
        loop.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()