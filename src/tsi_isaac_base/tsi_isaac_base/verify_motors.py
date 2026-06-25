#!/usr/bin/env python3
"""
tsi_isaac_base.verify_motors
============================

Standalone test that drives each wheel sequentially at three target
velocities (low, mid, high), reads encoder feedback, and prints the
measured-vs-commanded delta. Used after install or after motor
maintenance to spot-check closed-loop tracking.

This script is **direct hardware**, not ROS. It opens the I²C bus
itself and uses the same MotorDriver and motor_calib modules the
ROS driver_node uses. **Do not run it while driver_node is also
running** -- they would fight over the I²C bus.

Usage:
    # Lift the robot off the ground first.
    ros2 run tsi_isaac_base verify_motors --ros-args -p i2c_bus:=7
"""

import argparse
import time
from typing import List, Tuple

try:
    from .motor_driver import MotorDriver
    from .motor_calib import (
        pwm_for_velocity,
        MIN_TICKS_PER_SEC,
        N_MOTORS,
    )
except ImportError:  # pragma: no cover (script invocation fallback)
    from tsi_isaac_base.motor_driver import MotorDriver
    from tsi_isaac_base.motor_calib import (
        pwm_for_velocity,
        MIN_TICKS_PER_SEC,
        N_MOTORS,
    )


# Test points (ticks/s). Chosen to span the controllable range:
#   - low:  just above the M4 stiction floor
#   - mid:  comfortable cruise
#   - high: well below saturation, leaves headroom for closed loop
TEST_TARGETS = [600, 3000, 6000]

SETTLE_TIME_S = 1.0   # let the wheel reach steady state before measuring
MEASURE_TIME_S = 1.0  # how long we average rate over


def measure_rate(drv: MotorDriver, motor_idx: int, target: int,
                 settle: float, measure: float) -> Tuple[int, float]:
    """Drive motor `motor_idx` at the open-loop PWM that should
    produce `target` ticks/s. Returns (commanded_pwm, measured_rate).

    Other motors are commanded zero PWM; only one wheel turns at a
    time. This isolates per-motor stiction and dynamics.
    """
    pwm = pwm_for_velocity(motor_idx, target)
    cmd = [0, 0, 0, 0]
    cmd[motor_idx] = pwm
    drv.control_pwm(*cmd)

    # Settle.
    time.sleep(settle)

    # Measure: take starting deltas (clears any accumulated count) and
    # then re-read after measure_time. read_10_encoder returns the
    # delta since the previous read of those registers, so the first
    # call zeroes the accounting.
    drv.read_10_encoder()
    t0 = time.time()
    time.sleep(measure)
    deltas = drv.read_10_encoder()
    dt = time.time() - t0
    rate = deltas[motor_idx] / dt
    drv.stop()
    return pwm, rate


def main() -> int:
    ap = argparse.ArgumentParser(description='Per-wheel closed-loop verifier')
    ap.add_argument('--bus', type=int, default=7,
                    help='I2C bus number (default 7 on Jetson Orin Nano)')
    ap.add_argument('--addr', type=lambda x: int(x, 0), default=0x26,
                    help='Quad-MD board address (default 0x26)')
    # Filter out ROS args if invoked via `ros2 run`.
    args, _ = ap.parse_known_args()

    print('=== verify_motors ===')
    print(f'Lift the robot off the ground.')
    print(f'Connecting I2C bus {args.bus} addr 0x{args.addr:02x} ...')
    drv = MotorDriver(bus_id=args.bus, addr=args.addr)
    drv.stop()
    time.sleep(0.5)

    fail = 0
    print()
    print(f'  motor   target   pwm     measured     error      pct')
    print(f'  ' + '-' * 60)
    for motor in range(N_MOTORS):
        for target in TEST_TARGETS:
            try:
                pwm, rate = measure_rate(
                    drv, motor, target, SETTLE_TIME_S, MEASURE_TIME_S,
                )
            except KeyboardInterrupt:
                drv.stop()
                print('\nAborted.')
                return 130
            err = rate - target
            pct = (err / target) * 100.0 if target != 0 else 0.0
            ok = abs(pct) < 25.0   # 25% open-loop error is normal pre-PI
            mark = 'OK' if ok else 'FAIL'
            if not ok:
                fail += 1
            print(f'  M{motor+1:1d}      {target:5d}   {pwm:5d}   '
                  f'{rate:10.0f}   {err:+7.0f}   {pct:+5.1f}%  {mark}')
        time.sleep(0.5)
    drv.stop()

    print()
    if fail == 0:
        print('All targets within 25% open-loop. Calibration looks healthy.')
        return 0
    else:
        print(f'{fail} target(s) outside 25% tolerance. Re-run the calibration')
        print('sweep and update tsi_isaac_base/motor_calib.py.')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
