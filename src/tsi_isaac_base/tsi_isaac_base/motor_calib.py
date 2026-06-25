"""
tsi_isaac_base.motor_calib
==========================

Per-motor feedforward calibration tables for the Yahboom MD520 (1:56,
205 RPM) motors driving the mecanum base.

These tables map **commanded encoder rate (ticks/s)** to the **PWM
value** that produces approximately that rate in steady state, with
the wheel unloaded. Each motor has its own table because static
friction varies dramatically between physically-identical motors:

    motor   stiction   notes
    M1      ~PWM 50    smoothest of the four
    M2      ~PWM 50    fastest mid-range slope
    M3      ~PWM 110   moderate
    M4      ~PWM 195   highest stiction; sets the floor on minimum
                       reliable wheel velocity

Source data: a sweep with PWM ramped 0..2000 in steps of 5, with the
robot lifted off the ground, captured 2026-05-10.

How to retune
-------------
After any motor maintenance, mechanical change (worn bearings, swap
of a motor), or a battery type change, re-run the calibration sweep
in scripts/calibrate_motors.py and replace the table contents below.
The format is one (ticks_per_sec, pwm) anchor pair per row, sorted
by ticks_per_sec ascending. Linear interpolation between anchors is
used at runtime; below the lowest anchor the controller treats the
wheel as in-stiction and uses the stiction PWM as the open-loop
floor; above the highest anchor PWM saturates at PWM_MAX.

Why these numbers and not the YAML
----------------------------------
These are physical constants of *this specific* robot. They change
only when hardware changes. Putting them in source-controlled Python
keeps a clear history of the calibration; YAML would be 40 numbers
with no context. PI gains, deadband thresholds, watchdog timeouts,
and other tunables that change frequently live in YAML.

Saturation
----------
All four motors plateau in encoder rate around PWM ~1700-1800. PWM
above ~1800 produces no further speed but additional motor heat. We
clamp at 2000 to leave a margin; the runtime PI controller's
anti-windup also stops the integrator from pushing past saturation.
"""

from bisect import bisect_left
from typing import List, Tuple

# Number of motors on the base. M1=FL, M2=RL, M3=FR, M4=RR.
N_MOTORS = 4

# Hard ceiling on commanded PWM (the |int16| limit of register 0x07
# is ±32767, but the firmware doesn't usefully accelerate past ~1800;
# 2000 is a safe headroom).
PWM_MAX = 2000

# Per-motor stiction PWM. When a target velocity is requested whose
# magnitude is below MIN_TICKS_PER_SEC (see below), the controller
# outputs zero. When above, the feedforward immediately seeds at
# stiction so the wheel begins moving without an integrator ramp.
STICTION_PWM: Tuple[int, int, int, int] = (50, 50, 110, 200)

# Smallest commanded |ticks/s| that we attempt to control. Below
# this, the controller emits zero PWM and resets its integrator,
# rather than fighting stiction with tiny pulses. Set by the
# slowest reliable wheel (M4 at PWM~195 produces ~387 ticks/s; we
# round up slightly for margin).
MIN_TICKS_PER_SEC = 400

# Per-motor feedforward anchor tables. Format: list of (ticks/s, PWM)
# pairs, sorted ascending in ticks/s. Built from the calibration
# sweep dated 2026-05-10. The rate values are the absolute (positive)
# magnitudes; the runtime helper handles signs.
_FF_M1: List[Tuple[int, int]] = [
    (0,    0),     # explicit origin so interpolation is well-defined
    (1000, 110),
    (2000, 195),
    (3000, 295),
    (4000, 400),
    (5000, 510),
    (6000, 645),
    (7000, 790),
    (8000, 935),
    (9000, 1190),
    (9300, 1500),  # near saturation; needs significantly more PWM
]

_FF_M2: List[Tuple[int, int]] = [
    (0,    0),
    (1000, 100),
    (2000, 175),
    (3000, 270),
    (4000, 365),
    (5000, 470),
    (6000, 590),
    (7000, 720),
    (8000, 875),
    (9000, 1090),
    (9500, 1500),
]

_FF_M3: List[Tuple[int, int]] = [
    (0,    0),
    (1000, 105),
    (2000, 195),
    (3000, 295),
    (4000, 405),
    (5000, 530),
    (6000, 670),
    (7000, 815),
    (8000, 985),
    (9000, 1240),
    (9300, 1500),
]

_FF_M4: List[Tuple[int, int]] = [
    (0,    0),
    (1000, 295),    # stiction is much higher
    (2000, 405),
    (3000, 530),
    (4000, 660),
    (5000, 800),
    (6000, 945),
    (7000, 1100),
    (8000, 1280),
    (9000, 1500),
    (9300, 1800),
]

_FEEDFORWARD = (_FF_M1, _FF_M2, _FF_M3, _FF_M4)


def pwm_for_velocity(motor_idx: int, ticks_per_sec: float) -> int:
    """Return the open-loop PWM value (sign included) that the motor
    `motor_idx` (0..3) should receive to produce ``ticks_per_sec``
    encoder ticks per second, in steady state, unloaded.

    The motors are symmetric in PWM sign vs direction (positive PWM
    yields positive raw count change, modulo per-motor enc_sign
    correction in the driver), so the same table is used for both
    directions; we lookup |ticks/s| and reapply the sign.

    Below MIN_TICKS_PER_SEC (in magnitude), returns 0 -- the wheel
    can't be controlled at that low a rate without hunting, and we
    refuse to try.

    Above the highest anchor, returns PWM_MAX -- the motor is
    saturated and additional PWM produces only heat.
    """
    if not 0 <= motor_idx < N_MOTORS:
        raise IndexError(f'motor_idx {motor_idx} out of range 0..{N_MOTORS-1}')

    if abs(ticks_per_sec) < MIN_TICKS_PER_SEC:
        return 0

    sign = 1 if ticks_per_sec >= 0 else -1
    mag = abs(ticks_per_sec)

    table = _FEEDFORWARD[motor_idx]
    rates = [r for r, _ in table]
    pwms  = [p for _, p in table]

    # Above last anchor: saturate.
    if mag >= rates[-1]:
        return sign * PWM_MAX

    # Find right-side index for linear interpolation.
    i = bisect_left(rates, mag)
    if i == 0:
        # Shouldn't happen with origin at 0, but defensive.
        return sign * pwms[0]
    r_lo, r_hi = rates[i - 1], rates[i]
    p_lo, p_hi = pwms[i - 1], pwms[i]
    # Linear interpolation
    if r_hi == r_lo:
        return sign * p_lo
    frac = (mag - r_lo) / (r_hi - r_lo)
    pwm = p_lo + frac * (p_hi - p_lo)
    return sign * int(round(pwm))


def stiction_pwm_for(motor_idx: int) -> int:
    """Return this motor's stiction PWM (always positive). Used by
    the runtime PI controller as the floor for any non-zero
    commanded velocity, so the integrator never has to ramp from
    zero through the deadzone."""
    return STICTION_PWM[motor_idx]
