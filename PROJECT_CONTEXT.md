# Isaac Mobile Manipulator (`tsi_isaac`) — Project Context & Engineering Record

*Prepared as a development handoff and as supporting material for a
bachelor thesis. This document records the system architecture, the
development history, every major subsystem, the significant bugs and
their resolutions, and the known open items.*

*Scope note: this record is reconstructed from the development session
transcripts (2026-05-09 onward). The earliest session removed a prior
"VLA" component and began the Nav2 integration; detail before that point
is not captured here. Where exact figures matter, the session transcripts
are the primary source.*

---

## 1. System overview

Isaac is an autonomously-navigating mobile manipulator: a mecanum-wheeled
base carrying a 4-DOF arm and a depth camera, able to build a map of an
indoor environment, navigate to operator-set goals, and be teleoperated
through a phone/browser interface.

### 1.1 Hardware

| Subsystem | Component |
|---|---|
| Compute | NVIDIA Jetson Orin Nano, JetPack 6.2 |
| Base | Mecanum drive, 4× MD520 motors (1:56 gearbox, 97 mm wheels, encoder 2464 ppr) |
| Motor controller | Yahboom Quad-MD I²C board (bus 7, address 0x26) |
| Arm | RoArm-M2-S, 4-DOF, serial on `/dev/ttyUSB0` |
| Depth camera | Intel RealSense L515, USB3, mounted on the arm wrist (10° downward tilt per URDF) |
| Networking | WiFi client to an external access point |

A defining architectural fact: the depth camera is mounted **on the arm
wrist**, not on the chassis. This gives a movable sensor viewpoint but
couples perception to arm pose — a coupling that drives several design
decisions below.

### 1.2 Software platform

ROS 2 Humble, CycloneDDS RMW. Workspace `tsi_isaac_ws/` with seven
packages (~6,161 lines of Python plus configuration, measured 2026-05-20):

| Package | Responsibility |
|---|---|
| `tsi_isaac_base` | Closed-loop mecanum velocity control, emergency-stop latch |
| `tsi_isaac_arm` | RoArm-M2-S driver, Cartesian + per-joint control, joint-state feedback |
| `tsi_isaac_perception` | L515 camera node, depth gating |
| `tsi_isaac_nav` | RTAB-Map SLAM, Nav2 integration, scan filtering, goal bridge |
| `tsi_isaac_web` | Operator web UI and backend node |
| `tsi_isaac_description` | URDF robot model |
| `tsi_isaac_bringup` | Top-level launch composition, systemd autostart |

Current release line: **v1.0.0**.

---

## 2. Development history

The project moved through several distinct phases:

**Phase 1 — Single-package start.** The work began from a package
(`isaac_manual`) from which a prior component was removed, and Nav2
integration was added: depth-based SLAM, sensor fusion, and a web UI
with tap-on-map goal entry.

**Phase 2 — Architectural shift to a multi-package workspace.** The
single package was restructured into the seven-package `tsi_isaac_*`
workspace. This phase also introduced a closed-loop PI velocity
controller for the base and committed to RTAB-Map as the sole SLAM
system. A motor-characterisation campaign during this phase established
key hardware facts (see §4.1).

**Phase 3 — Nav2/SLAM bring-up and stabilisation.** Resolved Nav2
lifecycle activation, EKF startup, and TF-tree integrity; integrated a
user-supplied meshless URDF for accurate camera placement; shipped
v0.2.0, then v0.3.0.

**Phase 4 — SLAM debugging and feature batches.** An extended effort to
get RTAB-Map producing a usable occupancy grid (see §5.1), followed by
major web-UI and safety feature batches.

**Phase 5 — Hardening and operations.** Performance tuning, a package
audit, systemd autostart, robustness fixes, arm safety work, and the
perception/costmap dead-zone investigation.

---

## 3. Architecture and data flow

### 3.1 Control path

The base runs a **closed-loop PI velocity controller**. Motor
characterisation (Phase 2) found the Quad-MD board's "speed" command
mode unreliable, so the controller commands PWM directly and closes the
loop on wheel-encoder feedback. The controller multiplies every incoming
`Twist` by an operator speed scalar.

### 3.2 Perception and SLAM

The L515 publishes colour and depth. RTAB-Map performs graph-based SLAM
and produces the `/map` occupancy grid and the `map → odom` transform.
Crucially, RTAB-Map's occupancy grid is built **from a laser scan**
(`Grid/Sensor: 0`), not the depth image directly: the depth image is
converted to a `LaserScan` by `depthimage_to_laserscan`, then filtered
(see §3.4), then consumed.

### 3.3 Navigation

Nav2 plans on costmaps built from the live filtered `/scan`. The
costmaps do **not** use a static layer — they are purely live-sensor
costmaps. The controller is a `RotationShimController` wrapping DWB:
the shim rotates the robot to face the path before handing off to DWB
for following.

### 3.4 The scan-filter interception point

A custom node, `scan_filter_node`, sits between
`depthimage_to_laserscan` and all scan consumers:

```
depthimage_to_laserscan --/scan_raw--> [scan_filter] --/scan--> RTAB-Map, Nav2
```

It exists to neutralise "no-return" laser rays so that ray-tracing does
not clear real obstacles as free space (see §5.2 and §5.6).

### 3.5 Operator interface

The web node serves a phone/browser UI with a live camera view, a SLAM
map view with tap-to-set-goal, manual base teleoperation, and arm
control (Cartesian and per-joint). The robot pose marker on the map is
drawn from the `map → base_link` transform.

---

## 4. Hardware integration findings

### 4.1 Motor control

Motor characterisation produced per-motor PWM-versus-rate data and
established two facts that shaped the controller design: the board's
"control_speed" command behaves as a coarse binary rather than a
proportional speed, while "control_pwm" is properly proportional; and
EEPROM writes on the board do not persist across power cycles. The
controller therefore commands PWM and closes the loop in software every
boot rather than relying on stored board state.

### 4.2 Arm

The RoArm-M2-S reports joint feedback at 30 Hz on a dedicated
`/arm/joint_states` topic (kept separate from the merged `/joint_states`
to avoid a publisher feedback loop). The arm is commanded two ways:
Cartesian (XYZT, the firmware running inverse kinematics) and per-joint.
The firmware's command convention and its feedback convention differ —
a fact that had to be measured and accounted for (see §5.3).

### 4.3 L515 depth camera

Two hardware characteristics of the L515 drove significant work:

- **Raw depth units.** The L515 SDK returns depth as raw units scaled
  by a device-specific `depth_scale` (measured ≈ 0.00025 m/unit), not
  millimetres. This is read per session at startup and applied (see
  §5.1).
- **Minimum-range dead zone.** The L515 cannot measure depth closer
  than roughly 0.5 m. Obstacles inside this dead zone return no data.
  This is a hard sensor limitation and is the subject of §5.6 and §6.

---

## 5. Major engineering work — problems and resolutions

This section records the substantial bugs and features. Each entry
states the problem, the root cause where it was determined, and the
resolution.

### 5.1 Blank RTAB-Map occupancy grid

**Problem.** RTAB-Map ran but produced an empty occupancy grid; an
extended (~15-round) investigation.

**Root causes (chained).** Several independent faults: the camera frame
was published as `camera_link` instead of the REP-103 optical frame,
producing a 90° map tilt; the L515 raw-depth-unit scaling (§4.3) was not
applied, so depth values were meaningless; and the grid needed to be
sourced from the laser scan with the correct sync settings.

**Resolution.** Camera frame corrected to `camera_optical_frame`; a
depth-scale conversion added to the camera node (reads the device
`depth_scale` at startup); RTAB-Map reconfigured to build the grid from
the scan; the `rgbd_sync` component removed entirely. Verified on
hardware (a 0.9 m wall reads ≈ 0.92 m).

### 5.2 White rays through obstacles

**Problem.** Thin channels of false free space were carved through real
obstacles on the map.

**Root cause.** Depth-dropout laser rays read near maximum range;
ray-tracing then cleared every cell along those rays as free.

**Resolution.** The `scan_filter_node` (§3.4) was created. It rewrites
rays at or near `range_max` to `+inf`; ray-tracing does not clear along
an infinite ray. Ray-tracing itself was deliberately kept **on** — a
mobile manipulator must be able to re-clear objects that genuinely move,
so the fix corrects the false-clear at source rather than disabling the
feature.

### 5.3 Arm mapping-home detection

**Problem.** Logic that needed to know when the arm was at its
"mapping-home" pose compared against the wrong angle values.

**Root cause.** The firmware's command convention and feedback
convention differ; the home pose was specified in command convention
but compared against feedback.

**Resolution.** A separate feedback-convention home pose was measured
from the live arm and used for the comparison, with a wrap-safe angle
comparison helper.

### 5.4 Emergency stop and goal control

**Problem.** A goal set directly via Nav2's `/goal_pose` could not be
cancelled by an outside client, and an emergency stop routed through
Nav2 would be unreliable when the Nav2 controller was CPU-saturated.

**Resolution.** Two coordinated pieces:
- `goal_bridge_node` was made the **single owner** of the Nav2
  `NavigateToPose` action — it holds the goal handle, so it can cancel
  on request and report terminal status. Includes a cancel-race fix for
  a STOP arriving before the goal handle exists.
- The emergency stop was made **Nav2-independent**: the base controller
  subscribes to a latched `/estop` topic and, in its own 50 Hz loop,
  emits zero motor commands while latched — so it works even if Nav2 is
  overloaded. A strict Resume state machine in the web UI never
  auto-lifts the latch; it lifts only on confirmed terminal nav status.

### 5.5 Arm-pose depth gating

**Problem.** Because the camera is on the arm wrist, moving the arm
moves the camera, which corrupts the map.

**Resolution.** The arm node publishes whether the arm is at the
mapping-home pose. A `depth_gate_node` republishes depth to RTAB-Map
**only** when the arm is home; it fails safe (closed). Documented
caveat: the gated scan also feeds the Nav2 costmaps, so obstacle data
goes stale while the arm is off-home — safe only under a
stop-then-manipulate workflow.

### 5.6 Depth dead-zone false-clearing (investigated; not resolved in software)

**Problem.** An obstacle that approaches closer than the L515's ~0.5 m
dead zone returns no depth data; its previously-marked occupancy cells
were then cleared, so the robot could "forget" an obstacle directly in
front of it.

**Investigation.** A multi-round investigation. Facts established:
dead-zone obstacles produce `NaN` laser rays (confirmed by capture);
RTAB-Map's grid behaviour was identified via comparison with a
documented RTAB-Map issue on a similar robot; Nav2's costmap handles
`NaN` rays unpredictably. One incorrect intermediate fix (a costmap
`raytrace_min_range` change) did not resolve it.

**Attempted fix and why it was reverted.** `scan_filter_node` was
extended to rewrite dead-zone `NaN` rays to `+inf`. This was
**reverted**: `NaN` is emitted for many benign reasons (grazing
angles, non-reflective surfaces, any no-return bearing), not only
dead-zone obstacles. Rewriting all `NaN` to `+inf` told RTAB-Map's
occupancy grid that large portions of every scan were free space,
visibly degrading the map. The scan filter now passes `NaN` through
untouched ("no data / unknown") and only neutralises near-max-range
dropout rays — the §5.2 white-rays fix, which is correct and was
never in question.

**Status.** The dead-zone false-clearing is **not mitigated in
software**. It is a documented limitation — see §6.1 for the
operating envelope and the recommended resolutions.

### 5.6a Phantom far obstacles (range-parameter mismatch)

**Problem.** Beyond a certain distance, costmap cells were marked
occupied when nothing was there.

**Root cause.** The global costmap's obstacle layer had
`obstacle_max_range: 7.5` and `raytrace_max_range: 8.0` — template
defaults never tuned to this sensor. The filtered scan only reaches
`range_max: 5.0`. Marking obstacle returns out to 7.5 m, well beyond
where the depth-derived scan is reliable, turned noisy far returns
into phantom obstacles.

**Resolution.** Both costmaps' range parameters were brought into
agreement with the real scan: `obstacle_max_range` 4.5 m (inside the
5.0 m scan, so the noisy far edge cannot mark), `raytrace_max_range`
5.0 m (longer than the obstacle range, so a ray can always clear past
a marked obstacle).

### 5.7 Performance tuning

The Orin Nano runs the entire stack; several subsystems were tuned to
fit the compute budget:
- **Controller / DWB.** Controller frequency and DWB trajectory-sample
  counts were reduced to eliminate "control loop missed its desired
  rate" warnings.
- **RTAB-Map update rate.** A measurement script (`rate_probe.py`)
  established that RTAB-Map's largely single-threaded update pipeline
  sustains roughly 3.2–3.4 Hz on this hardware regardless of spare CPU
  cores. `Rtabmap/DetectionRate` was set to 3.0 Hz — a rate the node
  reliably meets — up from the original 2.0.

### 5.8 Arm-aware costmap and inflation

The costmap footprint was set to a polygon reflecting the arm's
forward reach (front edge ~0.42 m) rather than a circle. Because Nav2
derives the costmap's hard-blocked zone from the *smallest* footprint
dimension, inflation (`inflation_radius` 0.75, `cost_scaling_factor`
2.0) was tuned so the planner routes the *whole* footprint — including
the protruding arm — clear of obstacles.

### 5.9 Bounded-recovery behaviour tree

The stock Nav2 behaviour tree retries unreachable goals nearly
indefinitely. A custom BT caps the recovery retries so the robot
cleanly aborts an unreachable goal and reports failure.

### 5.10 Per-joint arm control

Per-joint control (base, shoulder, elbow, hand) was added to the web UI,
routed through the arm node's joint-command path. Work included: a
server-side press-and-hold mechanism matching the Cartesian controls
(so a held button drives the joint smoothly); a feedback-sync fix so a
per-joint move after Cartesian driving starts from the arm's true pose
rather than a stale setpoint; and a separate, larger hold step size
(`joint_hold_step_rad`, tuned to 0.20) so held motion is not sluggish.

### 5.11 Operations and robustness

- **systemd autostart.** A `tsi-isaac.service` unit with a
  network-readiness guard (`wait-for-network.sh`, blocks until a
  routable IP exists) and an environment-setup launcher
  (`start-stack.sh`). Designed so the web node's bind does not race an
  unconfigured network.
- **SQLite corruption fix.** RTAB-Map's database was corrupted by an
  unclean shutdown. The service `TimeoutStopSec` was raised to 120 s
  and `KillMode=mixed` set, so RTAB-Map always has time to close its
  database cleanly before being killed.
- **Diagnostic scripts.** `rate_probe.py` (RTAB-Map rate headroom) and
  `incident_monitor.py` (a passive observer that records a timestamped
  snapshot when the camera stream stalls or the robot pose jumps).
- **Package audit.** A full read of all seven packages; the codebase
  was found in good shape, with only minor cleanup needed.

### 5.12 Arm singularity (investigated; unmitigated, deferred to operator discipline)

**Problem.** Driving the arm so the wrist rises above the shoulder
reaches a configuration where the wrist and shoulder axes align — a
kinematic singularity. The firmware's inverse kinematics then demands a
violent joint velocity; the arm jerks, faults, and goes limp, which can
damage the servo.

**Work.** A Cartesian `z_max` ceiling was tried, then reverted — it was
both too restrictive and incomplete (the singularity is reachable from
non-vertical directions too, as it is a *configuration*, not a height).
A conservative-joint-limits mitigation (`shoulder_max_rad` 0.90,
`elbow_max_rad` 2.20, reduced from the mechanical range) was then
proposed but **ultimately omitted in favour of the default mechanical
limits** (`shoulder_max_rad` 1.57, `elbow_max_rad` 3.14 — the values
live in `arm.yaml`). The decision traded the singularity guard against
giving up usable workspace; in practice, operators are expected to
avoid driving the wrist above the shoulder.

**Honest status.** **The singularity is not mitigated in the current
build.** Driving the arm into the singular configuration will still
produce the violent IK response described above. The arm's link
lengths are in the URDF, so the true singular boundary could be
computed and enforced if a hard guard is later required (recommended
if the arm is operated by anyone unfamiliar with the failure mode).

---

## 6. Known limitations and future work

These are documented honestly as the current boundaries of the system.

### 6.1 Depth dead-zone obstacle persistence (primary limitation)

The single-depth-camera sensing has a ~0.5 m minimum-range dead zone.
Obstacles inside it return no data; a previously-mapped obstacle that
enters the dead zone can be cleared from the map (see §5.6). An attempt
to mitigate this in the scan filter was reverted because it degraded
the map, so the limitation is **not addressed in software** in the
current build.

**Operating envelope (where the system is sound).** For autonomous
navigation in environments where obstacles are walls and free space is
comfortably wider than the footprint-plus-dead-zone, the planner
maintains enough standoff that obstacles never enter the dead zone, and
the limitation is not reached. The limitation is relevant for: (a)
manual teleoperation into close quarters, and (b) low obstacles within
the manipulation workspace.

**Recommended resolutions, graduated:**

1. *Software (tier 1).* The Spatio-Temporal Voxel Layer (STVL), a
   maintained Nav2 costmap-layer plugin, provides **time-based obstacle
   decay**: a marked cell persists for a configurable duration without
   re-observation rather than clearing instantly. This directly
   addresses "obstacle forgotten too eagerly." Integration is install
   plus costmap configuration plus tuning the decay time; the main
   risk is the OpenVDB dependency on the Jetson's ARM architecture.

2. *Hardware (tier 2).* A fixed, chassis-mounted 2D LiDAR. A 2D LiDAR
   has a far smaller minimum range and a fixed scan plane, removing the
   dead zone for planar obstacles entirely. It is complementary to the
   wrist camera (the LiDAR sees a single height plane; the camera sees
   the lower 3D field), which is the standard mobile-robot sensor
   suite. This is the principled long-term fix.

### 6.2 Map-segment heading misalignment

Map segments built later in a run can be slightly rotated relative to
earlier ones — the map does not always close perfectly on itself.

**Root cause (analysed).** This is open-loop odometry drift,
insufficiently corrected by loop closure. Three contributing factors:

- *Mecanum wheel slip.* Mecanum rollers slip by design; wheel
  encoders then report rotation that did not physically occur.
- *No absolute heading reference.* The EKF (`ekf_params.yaml`) was
  examined and found **correctly configured**: it fuses wheel
  *velocities* only (absolute wheel pose is deliberately not trusted,
  because of slip) plus the IMU's yaw *rate*. However, the L515's
  BMI085 is a 6-DOF IMU with no magnetometer and reports no
  orientation — so neither sensor provides an *absolute* heading.
  Heading is obtained by integrating yaw rate, and any integrated
  rate drifts without bound. Re-weighting the fusion toward the IMU
  would not fix this: both sensors supply yaw *rate*, so the drift is
  structural, not a mistuning.
- *Limited loop closure.* RTAB-Map's loop closure is the mechanism
  that would correct this drift on revisiting a known place. The
  wrist-mounted, downward-tilted camera has a constrained field of
  view, reducing the frequency and strength of loop closures.

**Status.** A characterised limitation, not a bug — the fusion is
correctly designed and the drift is inherent to the sensor suite. The
EKF is intentionally left untuned for this: covariance changes would
not add an absolute reference and risk destabilising a working filter.

**Recommended resolutions, graduated:**

1. *Hardware — absolute heading.* A 9-DOF IMU (with magnetometer)
   provides an absolute heading reference, directly bounding the yaw
   drift the current 6-DOF IMU cannot.
2. *Hardware — loop closure.* The same fixed, forward-facing
   chassis sensor recommended in §6.1 (a 2D LiDAR, or a chassis
   camera) would see more consistent structure than the wrist camera,
   raising loop-closure rates and letting SLAM correct the drift it
   currently cannot. The §6.1 and §6.2 recommendations therefore
   reinforce each other: one added sensor improves both.

### 6.3 URDF `base_footprint` joint

The URDF's `base_footprint` joint has its parent and child reversed
relative to REP-105. This is a latent issue that interacts with the TF
tree, the EKF, and the costmaps. It was deliberately deferred because
correcting it requires re-testing the whole transform chain on
hardware.

### 6.4 Intermittent issues under observation

- **Colour stream death.** The L515 colour stream stopped once and did
  not recover. `incident_monitor.py` is deployed to capture diagnostic
  data if it recurs.
- **Pose-jump / trace mangling.** The robot pose occasionally appeared
  to jump. Believed improved; `incident_monitor.py` watches for
  recurrence.

### 6.5 Arm singularity boundary

The wrist singularity (§5.12) is **not guarded in software**. The
proposed conservative-joint-limit mitigation was ultimately omitted in
favour of the default mechanical limits, so the singular configuration
is reachable from both the Cartesian and per-joint command paths. The
rigorous fix is to compute the singular surface from the URDF link
lengths and enforce it in `arm_node`.

---

## 7. Engineering lessons

Several lessons recurred across the project and are worth recording:

- **Measure before theorising.** The most costly debugging rounds came
  from acting on a plausible theory before confirming it (the depth
  scale, the mapping-home convention, the dead-zone `raytrace_min_range`
  attempt). The rounds that resolved cleanly were the ones preceded by
  a measurement or a capture.
- **Check how a problem is solved elsewhere.** The dead-zone
  investigation converged once existing RTAB-Map and Nav2 issues and
  documentation were consulted, rather than reasoning from first
  principles alone.
- **An emergency stop must not depend on the subsystem it protects
  against.** The estop was moved to the base driver precisely so a
  saturated Nav2 cannot prevent it.
- **Distinguish a fix from a mitigation, and a hazard from a cosmetic
  fault.** Several issues (the singularity, the dead zone) are bounded
  and mitigated rather than solved; saying so plainly is more useful
  than over-claiming.
- **Sensor limitations are not bugs.** 