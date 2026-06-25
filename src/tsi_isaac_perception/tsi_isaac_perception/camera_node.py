#!/usr/bin/env python3
"""
tsi_isaac_perception.camera_node
========================

Intel RealSense L515 publisher.

Publishes:
  /camera/color   sensor_msgs/Image   BGR8
  /camera/depth   sensor_msgs/Image   16UC1 raw  OR  RGB8 colorized
  /imu/data_raw   sensor_msgs/Imu     accel + gyro (BMI085, 200/200 Hz)

Optimised for Jetson Orin Nano + JetPack 6 + jetsonhacks-patched
uvcvideo + librealsense V4L2 backend (FORCE_RSUSB_BACKEND=OFF).
With CycloneDDS RMW, this node sustains ~25 FPS for both streams
at 640x480.

Required environment:
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
The default FastDDS RMW caps Image publish rate at ~3-6 Hz due to
its allocator pattern with messages >500 KB.

The msg.data assignment uses array.array('B', ...) — bypasses an
O(n) Python validation pass in rclpy that costs ~150 ms per
Image at 640x480 BGR8. With this trick publish drops to ~3 ms.

IMU pipeline
------------
The L515 has a Bosch BMI085 6-DOF IMU (accel + gyro) reachable via
the same librealsense pipeline. Accel and gyro stream at independent
rates (default 200 Hz each), arriving as separate motion frames.

We pair them by holding the most recent gyro sample and emitting a
unified sensor_msgs/Imu on /imu/data_raw whenever an accel sample
lands. This keeps timestamps tight on accel (the dominant signal for
EKF lateral correction) and gives the gyro a free ride. Orientation
is left empty (orientation_covariance[0] = -1, the standard "not
reported" sentinel) — run imu_filter_madgwick downstream if you need
fused orientation, or feed /imu/data_raw straight into
robot_localization which only uses accel + gyro.

The IMU's frame_id matches camera_link by default (the stream
extrinsic is small enough relative to L515 odometry noise that we
treat them as colocated). Set ``imu_frame`` to ``camera_imu_link``
and add the precise extrinsic in the URDF if you need it.
"""

import array
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
)
from sensor_msgs.msg import Image, Imu, CameraInfo

try:
    import numpy as np
except ImportError as exc:
    raise SystemExit("numpy is required for camera_node") from exc

try:
    import pyrealsense2 as rs
except ImportError as exc:
    raise SystemExit(
        "pyrealsense2 not found. On Jetson with the patched uvcvideo + "
        "librealsense built without FORCE_RSUSB_BACKEND, this is the "
        "system install. Verify with `python3 -c \"import pyrealsense2\"`."
    ) from exc


class RealsenseL515Node(Node):

    def __init__(self):
        super().__init__('tsi_isaac_camera')

        # Shared defaults — used when a per-stream override is 0 or absent.
        self.declare_parameter('width',  640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps',     30)

        # Per-stream overrides (0 = fall back to the shared default).
        # Lets you e.g. run color at 640x480@30 and depth at 320x240@30,
        # or swap which stream is the higher-resolution one.
        self.declare_parameter('color_width',  0)
        self.declare_parameter('color_height', 0)
        self.declare_parameter('color_fps',    0)
        self.declare_parameter('depth_width',  0)
        self.declare_parameter('depth_height', 0)
        self.declare_parameter('depth_fps',    0)

        # Toggles.
        self.declare_parameter('enable_color', True)
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_align', False)
        # 'raw' = 16UC1 Z16 (cheap, downstream-friendly).
        # 'colorized' = RGB8 jet-style heatmap (visualisation only).
        self.declare_parameter('depth_format', 'raw')

        # IMU stream (BMI085 on the L515). Off by default; enable for
        # Nav2 EKF fusion or any visual-inertial pipeline.
        self.declare_parameter('enable_imu',  False)
        # Per-stream rates (Hz). The L515 supports 100/200/400 for both
        # accel and gyro on the BMI085. 200 is a good default for indoor
        # mobile robotics.
        self.declare_parameter('accel_fps',   200)
        self.declare_parameter('gyro_fps',    200)
        # Run motion sensors on a separate background pipeline rather
        # than the depth/color one. Recommended -- the depth pipeline
        # blocks on wait_for_frames and motion frames have very
        # different timing; mixing them in one pipeline produces stalls
        # on some L515 firmwares. Set false only if you've verified
        # combined-pipeline works on your unit.
        self.declare_parameter('imu_separate_pipeline', True)

        # Topics.
        self.declare_parameter('color_topic', 'camera/color')
        self.declare_parameter('depth_topic', 'camera/depth')
        self.declare_parameter('imu_topic',   'imu/data_raw')
        # frame_id stamps color/depth/camera_info -- must be the
        # REP-103 optical frame (RTAB-Map projects depth from it).
        # imu_frame stamps the IMU -- stays the camera body frame.
        # See perception.yaml for the full rationale.
        self.declare_parameter('frame_id',    'camera_optical_frame')
        self.declare_parameter('imu_frame',   'camera_link')

        w = int(self.get_parameter('width').value)
        h = int(self.get_parameter('height').value)
        f = int(self.get_parameter('fps').value)

        def _or(name, default):
            v = int(self.get_parameter(name).value)
            return v if v > 0 else default

        self.color_w   = _or('color_width',  w)
        self.color_h   = _or('color_height', h)
        self.color_fps = _or('color_fps',    f)
        self.depth_w   = _or('depth_width',  w)
        self.depth_h   = _or('depth_height', h)
        self.depth_fps = _or('depth_fps',    f)

        self.enable_color = bool(self.get_parameter('enable_color').value)
        self.enable_depth = bool(self.get_parameter('enable_depth').value)
        self.enable_align = bool(self.get_parameter('enable_align').value)
        self.depth_format = str(self.get_parameter('depth_format').value).lower()
        if self.depth_format not in ('raw', 'colorized'):
            self.get_logger().warn(
                f"depth_format={self.depth_format!r} unknown; using 'raw'"
            )
            self.depth_format = 'raw'

        self.enable_imu = bool(self.get_parameter('enable_imu').value)
        self.accel_fps  = int(self.get_parameter('accel_fps').value)
        self.gyro_fps   = int(self.get_parameter('gyro_fps').value)
        self.imu_separate_pipeline = bool(
            self.get_parameter('imu_separate_pipeline').value
        )

        color_topic = str(self.get_parameter('color_topic').value)
        depth_topic = str(self.get_parameter('depth_topic').value)
        imu_topic   = str(self.get_parameter('imu_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)

        if not (self.enable_color or self.enable_depth or self.enable_imu):
            raise RuntimeError(
                'camera_node: color, depth, and IMU all disabled. '
                'Enable at least one stream.'
            )

        # QoS choices for the camera streams.
        #
        # Color  -> SENSOR_DATA (BEST_EFFORT). High-rate, lossy is fine,
        #           and subscribers like the web MJPEG bridge explicitly
        #           opt into best-effort.
        #
        # Depth  -> RELIABLE/KEEP_LAST(5). depthimage_to_laserscan and
        #           Nav2's costmap layers in Humble default to RELIABLE
        #           subscribers; offering BEST_EFFORT here causes a QoS
        #           mismatch and they receive nothing -- which manifests
        #           as an empty /scan, no SLAM convergence, and no map.
        #           RELIABLE publishers can still serve BEST_EFFORT
        #           subscribers (it's a strict superset), so the web UI
        #           depth view still works.
        #
        # IMU    -> SENSOR_DATA. robot_localization opts into best-effort
        #           via its own QoS profile, and the rate (~200 Hz) is
        #           too high to want reliable delivery anyway.
        depth_qos = QoSProfile(
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        # Use the same RELIABLE QoS for color that we already use for
        # depth. RTAB-Map's rgbd_sync needs RELIABLE on /camera/color
        # and /camera/color/camera_info; the web_node MJPEG bridge
        # subscribes BEST_EFFORT and will still receive (a RELIABLE
        # publisher serves a BEST_EFFORT subscriber).
        color_qos = depth_qos
        # Image publishers
        self.color_pub = self.create_publisher(
            Image, color_topic, color_qos,
        ) if self.enable_color else None
        self.depth_pub = self.create_publisher(
            Image, depth_topic, depth_qos,
        ) if self.enable_depth else None
        # IMU
        self.imu_pub = self.create_publisher(
            Imu, imu_topic, qos_profile_sensor_data,
        ) if self.enable_imu else None

        # CameraInfo publishers. Match the QoS of the matching image
        # stream so consumers using a Synchronizer pair them up.
        self.color_info_pub = self.create_publisher(
            CameraInfo, color_topic + '/camera_info', color_qos,
        ) if self.enable_color else None
        self.depth_info_pub = self.create_publisher(
            CameraInfo, depth_topic + '/camera_info', depth_qos,
        ) if self.enable_depth else None
        # Latched CameraInfo messages (intrinsics don't change at
        # runtime); built once in _build_camera_infos and re-stamped
        # alongside each Image publish.
        self._color_info: Optional[CameraInfo] = None
        self._depth_info: Optional[CameraInfo] = None

        # Build pipeline.
        self.pipeline = rs.pipeline()
        config = rs.config()
        if self.enable_depth:
            config.enable_stream(
                rs.stream.depth, self.depth_w, self.depth_h,
                rs.format.z16, self.depth_fps,
            )
        if self.enable_color:
            config.enable_stream(
                rs.stream.color, self.color_w, self.color_h,
                rs.format.bgr8, self.color_fps,
            )
        # IMU streams on the same pipeline ONLY if explicitly requested
        # (off by default; see parameter docstring).
        if self.enable_imu and not self.imu_separate_pipeline:
            config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, self.accel_fps)
            config.enable_stream(rs.stream.gyro,  rs.format.motion_xyz32f, self.gyro_fps)

        enabled = []
        if self.enable_color:
            enabled.append(f'color {self.color_w}x{self.color_h}@{self.color_fps}')
        if self.enable_depth:
            enabled.append(
                f'depth {self.depth_w}x{self.depth_h}@{self.depth_fps} '
                f'({self.depth_format})'
            )
        if self.enable_imu:
            enabled.append(
                f'imu accel@{self.accel_fps} gyro@{self.gyro_fps}'
                + (' (separate)' if self.imu_separate_pipeline else ' (combined)')
            )
        self.get_logger().info('Opening L515: ' + ', '.join(enabled))
        # Only start the main (depth/color) pipeline if there are
        # video streams to drive it. IMU-only mode runs entirely on
        # the separate IMU pipeline below.
        if self.enable_color or self.enable_depth or (
            self.enable_imu and not self.imu_separate_pipeline
        ):
            try:
                self.profile = self.pipeline.start(config)
            except RuntimeError as exc:
                # Most common cause: another camera_node (or
                # realsense-viewer / realsense-ros) is still holding
                # the device. Give the operator a recipe rather than
                # a raw VIDIOC traceback.
                msg = str(exc)
                if 'busy' in msg.lower() or 'errno=16' in msg.lower():
                    self.get_logger().error(
                        f'L515 reports busy: {exc}. Another process is '
                        f'still using the camera. Try:\n'
                        f'  pkill -f camera_node\n'
                        f'  pkill -f realsense-viewer\n'
                        f'  sudo lsof | grep -E "(video|/dev/bus/usb)" | '
                        f'grep -v grep\n'
                        f'If nothing else has it open, the kernel '
                        f'uvcvideo state may be stuck; '
                        f'try replugging the L515 USB cable.'
                    )
                raise
        else:
            self.profile = None

        # Build CameraInfo messages from the live stream intrinsics.
        # Required for downstream consumers like
        # depthimage_to_laserscan that need fx/fy/cx/cy to project
        # depth pixels into the world.
        self._build_camera_infos()

        # Depth-unit conversion factor.
        #
        # The L515's depth frame get_data() buffer is in raw device
        # UNITS, not millimetres. The metres-per-unit factor depends
        # on the depth visual preset the camera boots in, and it is
        # NOT constant between sessions -- the L515 was observed
        # reporting depth_scale 0.00025 (0.25 mm/unit) in one
        # session, so a wall at 0.92 m read as raw 3690.
        #
        # The ROS '16UC1' depth encoding is DEFINED as millimetres,
        # and every downstream consumer (RTAB-Map, the web colorizer,
        # depthimage_to_laserscan) assumes mm. So we must convert:
        #   millimetres = raw_units * depth_scale_m_per_unit * 1000
        #
        # We read depth_scale from the device every startup and
        # apply exactly it -- no hardcoded assumption, no special
        # case. Whatever preset the L515 boots in, the device tells
        # us the scale and the conversion is correct.
        self._depth_units_to_mm = 1.0   # fallback: assume already-mm
        if self.profile is not None and self.enable_depth:
            try:
                dsensor = self.profile.get_device().first_depth_sensor()
                scale_m = float(dsensor.get_depth_scale())  # metres/unit
                self._depth_units_to_mm = scale_m * 1000.0  # -> mm/unit
                self.get_logger().info(
                    f'L515 depth_scale = {scale_m:.8f} m/unit '
                    f'-> converting raw depth by x{self._depth_units_to_mm:.4f} '
                    f'to publish true millimetres'
                )
            except Exception as exc:
                self.get_logger().warn(
                    f'Could not read depth_scale ({exc}); publishing the '
                    f'raw depth buffer unconverted (assumed already mm).'
                )

        # Optional align (depth -> color frame). Skipped by default; set
        # enable_align=true if downstream expects pixel-registered RGBD.
        # Costs ~5-10 ms per frame at 640x480.
        if (self.enable_align and self.enable_color and self.enable_depth):
            self.align = rs.align(rs.stream.color)
            self.get_logger().info('  + depth aligned to color')
        else:
            self.align = None

        # Colorizer only constructed when actually used.
        self.colorizer = (
            rs.colorizer() if (self.enable_depth and self.depth_format == 'colorized')
            else None
        )
        if self.colorizer:
            self.colorizer.set_option(rs.option.color_scheme, 0)  # Jet

        # IMU pairing state. Latest gyro sample (rad/s) and its timestamp;
        # accel arrivals trigger publish.
        self._imu_lock = threading.Lock()
        self._gyro_xyz = (0.0, 0.0, 0.0)
        self._gyro_have = False

        # Stop event must exist BEFORE any background thread is spawned --
        # both _imu_loop and _capture_loop check it as their loop guard.
        # Initializing it later created an AttributeError race when the
        # IMU thread started reading it before the main thread reached
        # the assignment.
        self._stop = threading.Event()
        self._thread = None
        self._imu_thread = None

        # Optional separate IMU pipeline (recommended). librealsense
        # treats motion sensors as their own subdevice; running them
        # in their own pipeline isolates timing from the depth/color
        # wait_for_frames loop.
        self.imu_pipeline = None
        if self.enable_imu and self.imu_separate_pipeline:
            self._start_imu_pipeline()

        # Capture thread for video streams. Only run if we actually
        # opened a depth/color pipeline; otherwise IMU-only mode.
        if self.profile is not None:
            self._thread = threading.Thread(
                target=self._capture_loop, daemon=True, name='rs_capture',
            )
            self._thread.start()

        self.get_logger().info('camera_node up')

    # ------------------------------------------------------------------ #

    def _capture_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=2000)
            except RuntimeError as exc:
                self.get_logger().warn(
                    f'wait_for_frames timed out: {exc}',
                    throttle_duration_sec=2.0,
                )
                continue

            if self.align is not None:
                frames = self.align.process(frames)

            stamp = self.get_clock().now().to_msg()

            if self.enable_color:
                color = frames.get_color_frame()
                if color:
                    self._publish_bgr(color, stamp)

            if self.enable_depth:
                depth = frames.get_depth_frame()
                if depth:
                    if self.depth_format == 'raw':
                        self._publish_depth_raw(depth, stamp)
                    else:
                        self._publish_depth_colorized(depth, stamp)

            # Combined-pipeline IMU branch: walk all motion frames in
            # this frameset. Only used when imu_separate_pipeline=false.
            if self.enable_imu and not self.imu_separate_pipeline:
                for f in frames:
                    if not f.is_motion_frame():
                        continue
                    self._on_motion_frame(f, stamp)

    # ------------------------------------------------------------------ #
    # Publishing helpers — all use array.array('B', ...) for the data
    # assignment. See module docstring for why.
    # ------------------------------------------------------------------ #

    def _build_camera_infos(self) -> None:
        """Construct the per-stream CameraInfo messages from the live
        rs.video_stream_profile intrinsics.

        We build these once at startup. Re-stamp on each publish; the
        intrinsics themselves don't change at runtime. If the profile
        isn't available (e.g. IMU-only mode), leave the relevant
        CameraInfo as None and the publish helpers below will skip.
        """
        if self.profile is None:
            return
        # color
        if self.enable_color:
            try:
                vsp = (self.profile.get_stream(rs.stream.color)
                       .as_video_stream_profile())
                self._color_info = self._intrinsics_to_camera_info(
                    vsp.get_intrinsics(), self.frame_id,
                )
            except Exception as exc:
                self.get_logger().warn(
                    f'Could not read color intrinsics: {exc}',
                )
        # depth
        if self.enable_depth:
            try:
                vsp = (self.profile.get_stream(rs.stream.depth)
                       .as_video_stream_profile())
                self._depth_info = self._intrinsics_to_camera_info(
                    vsp.get_intrinsics(), self.frame_id,
                )
            except Exception as exc:
                self.get_logger().warn(
                    f'Could not read depth intrinsics: {exc}',
                )

    @staticmethod
    def _intrinsics_to_camera_info(intr, frame_id: str) -> CameraInfo:
        """Turn rs.intrinsics into a sensor_msgs/CameraInfo.

        The L515 reports a Brown-Conrady distortion model
        (rs.distortion.brown_conrady) with k1..k5 in coeffs[]. ROS
        calls that 'plumb_bob' with the same five-coefficient layout.
        """
        info = CameraInfo()
        info.header.frame_id = frame_id
        info.width  = int(intr.width)
        info.height = int(intr.height)
        info.distortion_model = 'plumb_bob'
        # Distortion coefficients k1, k2, t1, t2, k3.
        info.d = [float(c) for c in intr.coeffs[:5]] if hasattr(intr, 'coeffs') else [0.0] * 5
        # Intrinsic 3x3 row-major.
        fx, fy, cx, cy = float(intr.fx), float(intr.fy), float(intr.ppx), float(intr.ppy)
        info.k = [fx, 0.0, cx,
                  0.0, fy, cy,
                  0.0, 0.0, 1.0]
        # Rectification (identity for monocular).
        info.r = [1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0]
        # Projection. For monocular: [K | 0].
        info.p = [fx, 0.0, cx, 0.0,
                  0.0, fy, cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _publish_color_info(self, stamp) -> None:
        if self._color_info is None or self.color_info_pub is None:
            return
        self._color_info.header.stamp = stamp
        self.color_info_pub.publish(self._color_info)

    def _publish_depth_info(self, stamp) -> None:
        if self._depth_info is None or self.depth_info_pub is None:
            return
        self._depth_info.header.stamp = stamp
        self.depth_info_pub.publish(self._depth_info)

    def _publish_bgr(self, frame, stamp):
        img = np.asanyarray(frame.get_data())  # H x W x 3 uint8 BGR
        h, w, _ = img.shape
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = h
        msg.width  = w
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = 3 * w
        msg.data = array.array('B', img.tobytes())
        self.color_pub.publish(msg)
        self._publish_color_info(stamp)

    def _publish_depth_raw(self, frame, stamp):
        raw = np.asanyarray(frame.get_data())  # H x W uint16, raw units
        # Convert raw L515 depth units -> millimetres using the
        # device-reported depth_scale (read once at startup into
        # _depth_units_to_mm). The L515 buffer is in raw units whose
        # size depends on the depth preset; the ROS '16UC1' encoding
        # is defined as millimetres and every consumer assumes mm.
        # Verified on-robot: depth_scale 0.00025 -> a wall at 0.92 m
        # reads raw 3690, and 3690 * 0.25 = 922 mm. Correct.
        #
        # raw 0 ("no return") stays 0 after scaling. Values are
        # clipped into the uint16 range; a 9 m reading is 9000 mm,
        # well inside it.
        if abs(self._depth_units_to_mm - 1.0) > 1e-6:
            mm = raw.astype(np.float32) * self._depth_units_to_mm
            img = np.clip(mm, 0, 65535).astype(np.uint16)
        else:
            # depth_scale already 1 mm/unit, or unreadable -> as-is.
            img = raw
        h, w = img.shape
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = h
        msg.width  = w
        msg.encoding = '16UC1'
        msg.is_bigendian = 0
        msg.step = 2 * w
        msg.data = array.array('B', img.tobytes())
        self.depth_pub.publish(msg)
        self._publish_depth_info(stamp)

    def _publish_depth_colorized(self, frame, stamp):
        colorized = self.colorizer.colorize(frame)
        img = np.asanyarray(colorized.get_data())  # H x W x 3 uint8 RGB
        h, w, _ = img.shape
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = h
        msg.width  = w
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = 3 * w
        msg.data = array.array('B', img.tobytes())
        self.depth_pub.publish(msg)
        self._publish_depth_info(stamp)

    # ------------------------------------------------------------------ #
    # IMU pipeline (optional, separate pipeline path)
    # ------------------------------------------------------------------ #

    def _start_imu_pipeline(self):
        """Open a dedicated rs.pipeline for the BMI085 motion sensor."""
        try:
            self.imu_pipeline = rs.pipeline()
            cfg = rs.config()
            cfg.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, self.accel_fps)
            cfg.enable_stream(rs.stream.gyro,  rs.format.motion_xyz32f, self.gyro_fps)
            self.imu_pipeline.start(cfg)
        except Exception as exc:
            self.get_logger().error(
                f'IMU pipeline failed to start: {exc}. Continuing without IMU.'
            )
            self.imu_pipeline = None
            return

        self._imu_thread = threading.Thread(
            target=self._imu_loop, daemon=True, name='rs_imu',
        )
        self._imu_thread.start()

    def _imu_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                frames = self.imu_pipeline.wait_for_frames(timeout_ms=1000)
            except RuntimeError as exc:
                self.get_logger().warn(
                    f'IMU wait_for_frames timed out: {exc}',
                    throttle_duration_sec=5.0,
                )
                continue
            stamp = self.get_clock().now().to_msg()
            for f in frames:
                if f.is_motion_frame():
                    self._on_motion_frame(f, stamp)

    def _on_motion_frame(self, frame, stamp):
        """Pair accel + gyro into a single sensor_msgs/Imu publish.

        Strategy: keep the latest gyro reading, emit on every accel
        arrival. This biases timestamps to accel (the sample most
        useful for EKF lateral correction) and avoids a stale-pair
        problem when one stream lags. Trade-off: gyro is reused
        between accel ticks, so high-frequency angular noise is
        slightly under-sampled compared to a true synchronised pair.
        """
        m = frame.as_motion_frame()
        if m is None:
            return
        d = m.get_motion_data()
        prof = m.get_profile()
        stream = prof.stream_type()
        if stream == rs.stream.gyro:
            with self._imu_lock:
                self._gyro_xyz = (float(d.x), float(d.y), float(d.z))
                self._gyro_have = True
            return
        if stream != rs.stream.accel:
            return
        if self.imu_pub is None:
            return
        with self._imu_lock:
            gx, gy, gz = self._gyro_xyz
            have_gyro = self._gyro_have
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        # Orientation not provided -- standard ROS sentinel.
        msg.orientation_covariance = [-1.0, 0.0, 0.0,
                                       0.0, 0.0, 0.0,
                                       0.0, 0.0, 0.0]
        # Linear acceleration. Units: m/s^2 (librealsense reports SI).
        msg.linear_acceleration.x = float(d.x)
        msg.linear_acceleration.y = float(d.y)
        msg.linear_acceleration.z = float(d.z)
        # Cov: small starting value; tune later from Allan variance.
        msg.linear_acceleration_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01,
        ]
        # Angular velocity. Units: rad/s.
        if have_gyro:
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz
            msg.angular_velocity_covariance = [
                0.001, 0.0, 0.0,
                0.0, 0.001, 0.0,
                0.0, 0.0, 0.001,
            ]
        else:
            # Mark unknown until a gyro sample arrives.
            msg.angular_velocity_covariance = [-1.0, 0.0, 0.0,
                                                0.0, 0.0, 0.0,
                                                0.0, 0.0, 0.0]
        self.imu_pub.publish(msg)

    # ------------------------------------------------------------------ #

    def destroy_node(self):
        self._stop.set()
        for thr in (self._thread, self._imu_thread):
            if thr is None:
                continue
            try:
                thr.join(timeout=1.0)
            except Exception:
                pass
        # Bound the pipeline.stop calls — they can hang on V4L2 driver
        # state transitions. Background them so Ctrl-C isn't blocked.
        stopper = threading.Thread(target=self._safe_pipeline_stop, daemon=True)
        stopper.start()
        stopper.join(timeout=2.0)
        if stopper.is_alive():
            self.get_logger().warn(
                'pipeline.stop() did not return within 2s; exiting anyway.'
            )
        super().destroy_node()

    def _safe_pipeline_stop(self):
        for p in (self.pipeline, self.imu_pipeline):
            if p is None:
                continue
            try:
                p.stop()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = RealsenseL515Node()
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