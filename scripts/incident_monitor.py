#!/usr/bin/env python3
"""
incident_monitor.py -- catch the intermittent failures in the act
==================================================================

Two bugs are intermittent and currently undiagnosed:

  1. The /camera/color stream dies and does not recover.
  2. The map-view trace gets "mangled" -- the robot pose jumps far
     out of bounds (the trace is drawn from the map->base_link TF,
     so a mangled trace == that transform jumped).

Both are won or lost on having evidence from the MOMENT they happen.
This monitor runs alongside the stack and, when it detects either
failure, writes a timestamped snapshot to ~/tsi_incidents/ so the
next debugging round has real data instead of guesswork.

It changes nothing -- pure observer. Run it in its own SSH window
while operating the robot:

    python3 scripts/incident_monitor.py

What it watches
---------------
  * /camera/color rate. If frames stop arriving for STALL_SEC, it
    records a CAMERA STALL incident: the camera_node log tail (to
    catch a Python traceback or a librealsense error), and the
    topic's publication state.

  * map->base_link TF. Every poll it computes how far the robot
    "moved" since the last sample. A planar robot cannot really
    jump more than JUMP_M metres between samples; a larger delta is
    a pose TELEPORT. It records a POSE JUMP incident: the jump
    distance, both poses, and the rtabmap log tail (to catch an
    accepted loop closure or a Reset right before the jump).

Each incident is one file: ~/tsi_incidents/incident_<time>_<kind>.txt
"""

import os
import math
import subprocess
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
import rclpy.time


# ---- tunables ----
STALL_SEC = 3.0      # no /camera/color frame for this long -> stall
JUMP_M    = 1.0      # map->base_link moving more than this between
                     # 2 Hz samples -> a teleport (a real robot at
                     # 0.25 m/s moves ~0.12 m per 0.5 s sample)
POLL_HZ   = 2.0
INCIDENT_DIR = os.path.expanduser('~/tsi_incidents')
# Re-arm guard: after an incident of a given kind, wait this long
# before recording another of the same kind, so one failure does
# not spam hundreds of files.
REARM_SEC = 30.0


def _journal_tail(grep_terms, lines=60):
    """Return the tail of the tsi-isaac journal filtered to lines
    matching any of grep_terms (case-insensitive)."""
    try:
        out = subprocess.check_output(
            ['journalctl', '-u', 'tsi-isaac', '-b', '--no-pager',
             '-n', '4000'],
            text=True, stderr=subprocess.DEVNULL, timeout=10.0)
    except Exception as exc:
        return f'(could not read journal: {exc})'
    keep = []
    for ln in out.splitlines():
        low = ln.lower()
        if any(t.lower() in low for t in grep_terms):
            keep.append(ln)
    return '\n'.join(keep[-lines:]) if keep else '(no matching lines)'


class IncidentMonitor(Node):

    def __init__(self):
        super().__init__('tsi_incident_monitor')
        os.makedirs(INCIDENT_DIR, exist_ok=True)

        # /camera/color is published RELIABLE by camera_node.
        cam_qos = QoSProfile(
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._last_color = None       # monotonic time of last frame
        self._color_seen = 0
        self.create_subscription(
            Image, '/camera/color', self._on_color, cam_qos)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._last_xy = None

        self._last_incident = {}      # kind -> monotonic time

        self.create_timer(1.0 / POLL_HZ, self._poll)
        self.get_logger().info(
            f'incident_monitor up. Watching /camera/color (stall '
            f'>{STALL_SEC}s) and map->base_link (jump >{JUMP_M}m). '
            f'Incidents -> {INCIDENT_DIR}/')

    def _on_color(self, _msg):
        self._last_color = time.monotonic()
        self._color_seen += 1

    def _poll(self):
        now = time.monotonic()
        self._check_camera(now)
        self._check_pose(now)

    # -- camera stall --------------------------------------------- #
    def _check_camera(self, now):
        if self._last_color is None:
            return                     # never started -- not a stall
        gap = now - self._last_color
        if gap >= STALL_SEC and self._rearmed('camera', now):
            self._record(
                'camera_stall',
                f'/camera/color stalled: no frame for {gap:.1f} s '
                f'(total frames seen this run: {self._color_seen}).',
                _journal_tail(
                    ['camera', 'realsense', 'l515', 'traceback',
                     'error', 'exception', 'usb'], lines=80),
            )

    # -- pose jump ------------------------------------------------ #
    def _check_pose(self, now):
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except Exception:
            return                     # TF not ready -- not a jump
        x = tf.transform.translation.x
        y = tf.transform.translation.y
        if self._last_xy is not None:
            lx, ly = self._last_xy
            d = math.hypot(x - lx, y - ly)
            if d >= JUMP_M and self._rearmed('pose', now):
                self._record(
                    'pose_jump',
                    f'map->base_link jumped {d:.2f} m between samples '
                    f'(~{1.0 / POLL_HZ:.1f}s apart).\n'
                    f'  previous: x={lx:.2f} y={ly:.2f}\n'
                    f'  current : x={x:.2f} y={y:.2f}',
                    _journal_tail(
                        ['loop closure', 'reset', 'rtabmap',
                         'odom'], lines=80),
                )
        self._last_xy = (x, y)

    # -- helpers -------------------------------------------------- #
    def _rearmed(self, kind, now):
        last = self._last_incident.get(kind, 0.0)
        if now - last < REARM_SEC:
            return False
        self._last_incident[kind] = now
        return True

    def _record(self, kind, summary, journal):
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(INCIDENT_DIR, f'incident_{ts}_{kind}.txt')
        body = (
            f'INCIDENT: {kind}\n'
            f'wall time: {datetime.now().isoformat()}\n'
            f'{"=" * 60}\n\n'
            f'{summary}\n\n'
            f'{"=" * 60}\n'
            f'relevant journal lines (tsi-isaac, this boot):\n'
            f'{"=" * 60}\n'
            f'{journal}\n'
        )
        try:
            with open(path, 'w') as f:
                f.write(body)
            self.get_logger().warn(
                f'INCIDENT [{kind}] recorded -> {path}')
        except Exception as exc:
            self.get_logger().error(
                f'could not write incident file: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = IncidentMonitor()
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
