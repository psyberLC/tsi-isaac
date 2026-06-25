#!/usr/bin/env python3
"""
rate_probe.py -- RTAB-Map DetectionRate headroom probe
======================================================

Run this WHILE the full stack is running, to decide whether
Rtabmap/DetectionRate (currently 2.0 Hz) can safely be raised.

It answers three questions:

  1. What /map publish rate are you ACTUALLY getting? (Often below
     the configured target -- if so, the CPU is already the limit.)

  2. How long does RTAB-Map take PER UPDATE? RTAB-Map publishes
     timing on /rtabmap/info. Compare that to the budget
     (1 / DetectionRate). Lots of spare time -> safe to push the
     rate up. Near the budget -> pushing the rate just drops frames.

  3. Is controller_server keeping its loop rate? RTAB-Map and the
     Nav2 controller share the Orin Nano's cores. If RTAB-Map is
     already loading the CPU, raising DetectionRate risks bringing
     back "Control loop missed its desired rate".

At the end it prints a VERDICT: a suggested DetectionRate, or a note
that the rate cannot usefully be raised.

Usage
-----
    # with the stack running, in a sourced shell:
    python3 scripts/rate_probe.py
    python3 scripts/rate_probe.py --duration 45   # longer sample

It only OBSERVES -- it changes nothing and is safe to run anytime.
"""

import argparse
import subprocess
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from nav_msgs.msg import OccupancyGrid

# /rtabmap/info carries per-update timing. The message type has been
# stable as rtabmap_msgs/msg/Info across recent RTAB-Map releases,
# but import defensively -- if it is unavailable the probe still runs
# using the /map rate + CPU sampling, just without the precise
# per-update time.
try:
    from rtabmap_msgs.msg import Info as RtabmapInfo
    HAVE_INFO = True
except Exception:
    HAVE_INFO = False


# Configured DetectionRate. The probe tries to read the live value
# from the running rtabmap node; if that fails it falls back to this
# constant. Keep the fallback in sync with rtabmap_params.yaml.
DEFAULT_DETECTION_RATE = 3.5


def _live_detection_rate():
    """Read Rtabmap/DetectionRate from the running rtabmap node, so
    the probe always compares against the rate actually in effect
    (not a stale hardcoded guess). Returns float or None."""
    try:
        out = subprocess.check_output(
            ['ros2', 'param', 'get', '/rtabmap', 'Rtabmap/DetectionRate'],
            text=True, stderr=subprocess.DEVNULL, timeout=5.0)
        # output like: "Double value is: 3.5"
        for tok in out.replace(':', ' ').split():
            try:
                return float(tok)
            except ValueError:
                continue
    except Exception:
        pass
    return None


class RateProbe(Node):

    def __init__(self):
        super().__init__('rtabmap_rate_probe')

        # /map: latched, RELIABLE. Use a matching QoS so we connect.
        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._map_stamps = deque(maxlen=400)
        self.create_subscription(
            OccupancyGrid, '/map', self._on_map, map_qos)

        # /rtabmap/info: per-update processing time.
        self._update_ms = deque(maxlen=400)
        self._info_seen = 0
        if HAVE_INFO:
            self.create_subscription(
                RtabmapInfo, '/rtabmap/info', self._on_info, 10)

    def _on_map(self, _msg):
        self._map_stamps.append(time.monotonic())

    def _on_info(self, msg):
        self._info_seen += 1
        # RTAB-Map's Info carries timing in different places across
        # versions. Try the common ones; record whatever we find as
        # the total per-update processing time in milliseconds.
        ms = None
        # Newer: msg.stats is a dict-like of named timings; the total
        # is usually "Timing/Total/ms".
        stats = getattr(msg, 'stats', None)
        try:
            if stats is not None:
                keys = list(getattr(stats, 'keys', lambda: [])())
                vals = list(getattr(stats, 'values', lambda: [])())
                d = dict(zip(keys, vals))
                for k in ('Timing/Total/ms', 'Timing/total/ms'):
                    if k in d:
                        ms = float(d[k])
                        break
        except Exception:
            pass
        if ms is not None:
            self._update_ms.append(ms)


def _rate_of(stamps):
    """Mean Hz and worst gap (s) from a deque of monotonic stamps."""
    if len(stamps) < 2:
        return 0.0, 0.0
    deltas = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps))]
    span = stamps[-1] - stamps[0]
    rate = (len(stamps) - 1) / span if span > 0 else 0.0
    return rate, max(deltas)


def _pid_of(name):
    """First PID whose command line contains `name`, or None."""
    try:
        out = subprocess.check_output(
            ['pgrep', '-f', name], text=True).strip().splitlines()
        return int(out[0]) if out else None
    except Exception:
        return None


def _cpu_percent(pid, sample_s=2.0):
    """Rough single-process CPU% over sample_s, from /proc jiffies."""
    if pid is None:
        return None

    def jiffies():
        try:
            with open(f'/proc/{pid}/stat') as f:
                parts = f.read().split()
            # utime=14, stime=15 (1-indexed in proc(5))
            return int(parts[13]) + int(parts[14])
        except Exception:
            return None

    j0 = jiffies()
    if j0 is None:
        return None
    t0 = time.monotonic()
    time.sleep(sample_s)
    j1 = jiffies()
    if j1 is None:
        return None
    dt = time.monotonic() - t0
    hz = 100.0  # USER_HZ on Linux/aarch64
    return 100.0 * (j1 - j0) / hz / dt


def _count_missed_rate(since_lines=4000):
    """Count recent 'Control loop missed its desired rate' lines in
    the controller_server log. Best-effort: scans the newest ROS log
    dir. Returns (count, note)."""
    import glob
    import os
    base = os.path.expanduser('~/.ros/log')
    try:
        dirs = sorted(glob.glob(os.path.join(base, '*')),
                      key=os.path.getmtime)
        if not dirs:
            return 0, 'no ROS log dir found'
        newest = dirs[-1]
        hits = 0
        for logf in glob.glob(os.path.join(newest, '*controller*')):
            try:
                with open(logf, errors='ignore') as f:
                    tail = f.readlines()[-since_lines:]
                hits += sum('missed its desired rate' in ln for ln in tail)
            except Exception:
                pass
        return hits, f'scanned {os.path.basename(newest)}'
    except Exception as exc:
        return 0, f'log scan failed: {exc}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=30.0,
                    help='measurement window in seconds (default 30)')
    args = ap.parse_args()

    # Use the rate the running node actually has, not a guess.
    detection_rate = _live_detection_rate()
    rate_src = 'read from running /rtabmap node'
    if detection_rate is None:
        detection_rate = DEFAULT_DETECTION_RATE
        rate_src = 'fallback constant (could not query /rtabmap)'

    print('=' * 60)
    print('RTAB-Map DetectionRate headroom probe')
    print(f'  Rtabmap/DetectionRate = {detection_rate} Hz '
          f'({rate_src})')
    print(f'  budget {1000.0 / detection_rate:.0f} ms/update')
    print(f'  sampling for {args.duration:.0f} s -- drive the robot '
          f'around for a representative load')
    if not HAVE_INFO:
        print('  NOTE: rtabmap_msgs not importable -- per-update timing '
              'unavailable; using /map rate + CPU only.')
    print('=' * 60)

    rclpy.init()
    node = RateProbe()

    t_end = time.monotonic() + args.duration
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)

    # CPU sampling (blocks ~2 s each; done after the spin window).
    rtab_pid = _pid_of('rtabmap')
    ctrl_pid = _pid_of('controller_server')
    rtab_cpu = _cpu_percent(rtab_pid)
    ctrl_cpu = _cpu_percent(ctrl_pid)

    map_rate, map_gap = _rate_of(node._map_stamps)
    missed, missed_note = _count_missed_rate()

    upd = list(node._update_ms)
    upd_mean = sum(upd) / len(upd) if upd else None
    upd_max = max(upd) if upd else None

    rclpy.shutdown()

    # ---- report ----
    print()
    print('RESULTS')
    print('-' * 60)
    print(f'  /map delivered rate : {map_rate:.2f} Hz '
          f'(worst gap {map_gap:.2f} s, {len(node._map_stamps)} msgs)')
    if upd_mean is not None:
        print(f'  RTAB-Map update time: mean {upd_mean:.0f} ms, '
              f'max {upd_max:.0f} ms  ({len(upd)} updates)')
    else:
        print('  RTAB-Map update time: unavailable '
              f'(/rtabmap/info msgs seen: {node._info_seen})')
    print(f'  CPU: rtabmap {rtab_cpu:.0f}%  '
          f'controller_server {ctrl_cpu:.0f}%'
          if rtab_cpu is not None and ctrl_cpu is not None
          else '  CPU: (one or both PIDs not found)')
    print(f'  controller "missed rate" events: {missed}  ({missed_note})')
    print()

    # ---- verdict ----
    print('VERDICT')
    print('-' * 60)
    budget_ms = 1000.0 / detection_rate

    if missed > 5:
        print('  Controller is ALREADY missing its loop rate. Do NOT')
        print('  raise DetectionRate -- the CPU is the bottleneck now.')
        print('  Lever instead: make each update cheaper (lower')
        print('  Vis/MaxFeatures, coarser Grid/CellSize).')
    elif upd_mean is None:
        print('  Per-update timing was unavailable (/rtabmap/info not')
        print('  seen), so headroom is inferred from the delivered rate.')
        # "Keeping up" = delivering essentially the configured rate.
        # A small margin (3%) absorbs sampling noise, but a rate
        # delivering meaningfully below target is NOT keeping up --
        # it just cannot be flattered by a wide tolerance band.
        if map_rate >= detection_rate * 0.97:
            suggest = round(detection_rate + 0.5, 1)
            print(f'  /map ({map_rate:.2f} Hz) is meeting the '
                  f'{detection_rate} Hz target with room to spare.')
            print(f'  SUGGESTED: a cautious step to {suggest} Hz; '
                  f're-run this probe afterwards.')
        else:
            # Delivering below target -> RTAB-Map cannot sustain the
            # configured rate. The right rate is at/just below what
            # it actually delivers; a higher config only adds lag.
            suggest = round(map_rate - 0.2, 1)
            deficit = detection_rate - map_rate
            print(f'  /map delivered ({map_rate:.2f} Hz) is BELOW the '
                  f'configured {detection_rate} Hz by {deficit:.2f} Hz')
            print('  -- RTAB-Map cannot sustain the configured rate.')
            print('  Configuring a rate it cannot meet only adds')
            print('  queueing lag; you do not get the higher rate.')
            print(f'  SUGGESTED: lower DetectionRate to ~{suggest} Hz '
                  f'(at/just under the measured delivered rate).')
    else:
        headroom = 1.0 - (upd_mean / budget_ms)
        print(f'  RTAB-Map uses {upd_mean:.0f} ms of the {budget_ms:.0f} ms'
              f' budget  ->  {headroom * 100:.0f}% headroom.')
        # Suggest a rate where mean update time stays under ~70% of
        # the new budget, AND the worst-case update still fits.
        safe_rate = detection_rate
        for cand in (3.0, 4.0, 5.0):
            cand_budget = 1000.0 / cand
            if upd_mean < 0.70 * cand_budget and upd_max < cand_budget:
                safe_rate = cand
        if safe_rate > detection_rate and missed == 0:
            print(f'  SUGGESTED: raise Rtabmap/DetectionRate to '
                  f'{safe_rate:.1f} Hz.')
            print('  Apply ONE step at a time, re-run this probe after')
            print('  each, and stop if "missed rate" events appear.')
        else:
            print('  SUGGESTED: keep DetectionRate at '
                  f'{detection_rate}. Either the per-update')
            print('  time leaves too little margin, or the worst-case')
            print('  update would not fit a faster budget.')
    print('=' * 60)


if __name__ == '__main__':
    main()
