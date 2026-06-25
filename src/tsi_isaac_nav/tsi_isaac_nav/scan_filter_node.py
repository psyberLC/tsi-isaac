#!/usr/bin/env python3
"""
tsi_isaac_nav.scan_filter_node
==============================

Cleans the LaserScan from depthimage_to_laserscan before it reaches
RTAB-Map's occupancy grid and Nav2's costmaps.

The problem it solves
---------------------
depthimage_to_laserscan converts a depth image column into one scan
range. When a column has NO valid depth pixel -- a depth dropout,
common on close, dark, specular or steeply-angled surfaces -- the
node still emits a range for that bearing, and that range comes out
at (or fractionally below) range_max. It is reported as if it were a
real "nothing here, all the way out" measurement.

RTAB-Map's grid ray-tracing then faithfully clears every cell along
that bogus max-range ray as free space -- carving a thin WHITE
channel straight through whatever real obstacle the dropout happened
in front of. Nav2 will then plan a path down that fake corridor.

The fix
-------
A dropout means "unknown", not "clear to infinity". The LaserScan
convention for "no return" is a range of +inf -- and ray-tracing
does NOT clear along an infinite ray. So this node rewrites any
range at or near range_max to +inf:

    depthimage_to_laserscan --/scan_raw--> [scan_filter] --/scan--> consumers

Ray-tracing stays ON (required for a mobile manipulator -- moved
objects must be re-cleared from the map). Genuine obstacle returns
are untouched, so real free space in front of them still clears
normally. Only the dropout-induced false max-range rays are
neutralised: they now clear nothing.

NaN rays are passed through UNTOUCHED. A NaN means "no data /
unknown" -- it is emitted for many benign reasons (grazing angles,
non-reflective surfaces, any no-return bearing), not only for
obstacles inside the depth sensor's near dead zone. NaN must NOT be
rewritten to +inf: doing so tells RTAB-Map's occupancy grid that
those bearings are free space, which carves large false-clear
regions into the map. The depth dead-zone limitation is documented
separately -- see PROJECT_CONTEXT.md for the STVL / 2D-LiDAR
roadmap.

Trade-off: a column that genuinely sees only distant open space also
reads near max-range and is likewise rewritten to +inf, so the map
clears distant free space slightly less eagerly. That is the safe
direction -- conservative free space is fine; false free space
through a wall is not.

Parameters
----------
max_range_eps : float
    A range within this many metres of the scan's range_max is
    treated as "no real hit" and rewritten to +inf. Default 0.20.

Subscribes:  /scan_raw   sensor_msgs/LaserScan
Publishes:   /scan       sensor_msgs/LaserScan
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
)

from sensor_msgs.msg import LaserScan


class ScanFilterNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_scan_filter')

        self.declare_parameter('scan_in',       'scan_raw')
        self.declare_parameter('scan_out',      'scan')
        self.declare_parameter('max_range_eps', 0.20)

        scan_in  = str(self.get_parameter('scan_in').value)
        scan_out = str(self.get_parameter('scan_out').value)
        self._eps = float(self.get_parameter('max_range_eps').value)

        # depthimage_to_laserscan publishes /scan with the default
        # (RELIABLE) QoS; the costmap and RTAB-Map subscribers expect
        # that. Match it on both ends so the filter is transparent.
        qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self._pub = self.create_publisher(LaserScan, scan_out, qos)
        self.create_subscription(LaserScan, scan_in, self._on_scan, qos)

        self.get_logger().info(
            f'scan_filter up. {scan_in} -> {scan_out}: ranges within '
            f'{self._eps:.2f} m of range_max rewritten to +inf '
            f'(neutralises depth-dropout false-clear rays).'
        )

    def _on_scan(self, msg: LaserScan) -> None:
        # Threshold: anything at or above (range_max - eps) is treated
        # as "no real hit" and rewritten to +inf so ray-tracing does
        # not clear along it.
        cutoff = msg.range_max - self._eps
        inf = float('inf')

        ranges = list(msg.ranges)
        rewritten = 0
        for i, r in enumerate(ranges):
            # Leave existing inf / NaN alone. A NaN means "no data /
            # unknown" -- NOT "free space" -- and is emitted for many
            # benign reasons (grazing angles, dark surfaces, any
            # no-return bearing). Rewriting NaN to +inf would tell
            # RTAB-Map's grid those bearings are free, carving false
            # clear regions into the map. Only genuine near-max-range
            # dropout rays are neutralised below.
            if r == inf or math.isnan(r):
                continue
            if r >= cutoff:
                ranges[i] = inf
                rewritten += 1

        out = LaserScan()
        # Copy every field through unchanged except the ranges.
        out.header          = msg.header
        out.angle_min       = msg.angle_min
        out.angle_max       = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment  = msg.time_increment
        out.scan_time       = msg.scan_time
        out.range_min       = msg.range_min
        out.range_max       = msg.range_max
        out.ranges          = ranges
        out.intensities     = msg.intensities
        self._pub.publish(out)

        # Throttled visibility: how many near-max dropout rays were
        # neutralised this scan. Throttled to once per ~5 s.
        if rewritten:
            self.get_logger().info(
                f'scan_filter: neutralised {rewritten} dropout '
                f'rays -> +inf',
                throttle_duration_sec=5.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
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
