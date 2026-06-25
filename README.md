# tsi_isaac

Multi-package ROS 2 (Humble) workspace for the **Isaac** mobile
manipulator: an omnidirectional mecanum base on a Yahboom Quad-MD
motor board, a Waveshare RoArm-M2-S 4-DOF arm, and an Intel
RealSense L515 LiDAR camera mounted on the arm's wrist.

## Workspace layout

```
tsi_isaac_ws/
├── src/
│   ├── tsi_isaac_base/         I²C motor bus owner; closed-loop PI per
│   │                           wheel @ 100 Hz; mecanum kinematics; wheel
│   │                           odometry -> /odom.
│   ├── tsi_isaac_arm/          RoArm-M2-S serial controller. Headless-
│   │                           safe (works under `ros2 launch` without
│   │                           a TTY).
│   ├── tsi_isaac_perception/   L515 driver (color + depth + IMU + per-
│   │                           stream CameraInfo, RELIABLE QoS for
│   │                           Nav2 / RTAB-Map compatibility).
│   ├── tsi_isaac_nav/          Nav2 + EKF + RTAB-Map config and launch;
│   │                           goal_bridge_node for web-UI cancel.
│   ├── tsi_isaac_web/          Phone web UI (HTTP + WS + MJPEG);
│   │                           robot-centred viewport for the Map view.
│   ├── tsi_isaac_description/  Meshless URDF (primitives only): 4x
│   │                           mecanum wheels, RoArm-M2-S kinematic
│   │                           chain matching the official spec,
│   │                           camera at the wrist with 10 deg forward
│   │                           pitch.
│   └── tsi_isaac_bringup/      Top-level launch composition.
├── README.md
└── OPERATIONS.md
```

End users normally interact only with `tsi_isaac_bringup`.

## Architectural highlights

### Closed-loop velocity control on the base

Open-loop PWM from `cmd_vel` worked for teleop but not for Nav2.
The four motors have wildly asymmetric stiction (M1/M2 start at
PWM 50, M4 needs PWM 200), and Nav2 commands sub-stiction
velocities routinely. Open-loop, the robot veered.

The architecture is:
```
control_node:   /cmd_vel -> mecanum IK -> 4 wheel velocities
                in ticks/s -> /motor_targets

driver_node:    /motor_targets -> per-wheel PI controller + per-motor
                feedforward -> I²C PWM (2000 max) -> encoder readback
                -> close the loop. 100 Hz.

odometry_node:  /motor_encoders -> forward kinematics -> /odom.
```

`tsi_isaac_base/motor_calib.py` holds per-motor feedforward tables
from a sweep dated 2026-05-10. Re-run the sweep and update the
tables after any motor maintenance.

### EKF sensor fusion (wheel odom + L515 IMU yaw rate)

`robot_localization`'s EKF fuses wheel-velocity odometry from
`tsi_isaac_odometry` with yaw rate from the L515's BMI085 IMU.
The EKF owns the `odom -> base_link` TF when running; wheel
odometry alone owns it when `use_ekf:=false`.

The IMU is fused as yaw-rate only (not accelerations): the
BMI085 doesn't report orientation, so without a tilt source we
can't subtract gravity reliably. Yaw rate is the most valuable
single channel for compensating mecanum wheel slip during turns.

### RTAB-Map sole SLAM backend

`slam_toolbox` is deprecated in this workspace. RTAB-Map provides
both 2D occupancy (`/map` for Nav2's costmap) and 3D point clouds
(`/rtabmap/cloud_map`).

The L515 is mounted on the arm's wrist with a 10 deg forward
tilt. The arm's "mapping home" pose (shoulder = pi/2, others = 0)
points the camera forward. `Grid/DepthRoiRatios` crops the
gripper out of the bottom of the depth frame so it doesn't
project into the occupancy grid as a moving obstacle.

### URDF describes the full kinematic chain

`tsi_isaac_description/urdf/tsi_isaac.urdf` is a meshless URDF
built from primitive shapes. It captures: chassis dimensions
(249.46 × 203.20 × 56.64 mm), four mecanum wheel positions,
the full RoArm-M2-S arm chain (shoulder -> elbow -> wrist ->
gripper) with kinematics matching the Waveshare spec, and the
camera mounted on the wrist with measured offsets.

The URDF provides the static transforms; `joint_state_publisher`
defaults the arm joints to the "mapping home" pose. When
`arm_node` gains joint feedback (future work), it'll publish
real joint angles on `/joint_states` and the TF tree will
update with the actual arm pose.

### Encoder constant

`pulses_per_rev = 2464` (= 11 encoder lines × 4 quadrature × 56
gearbox). Verified empirically against rated 205 RPM.

## Build

```bash
mkdir -p ~/tsi_isaac_ws/src
# unpack the archive so each tsi_isaac_* directory is under src/
cd ~/tsi_isaac_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Required apt packages (rosdep covers most; pyrealsense2 is not):

```bash
sudo apt install -y \
    ros-humble-nav2-bringup ros-humble-nav2-amcl \
    ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-controller ros-humble-nav2-planner \
    ros-humble-nav2-bt-navigator ros-humble-nav2-behaviors \
    ros-humble-nav2-smoother ros-humble-nav2-waypoint-follower \
    ros-humble-nav2-velocity-smoother \
    ros-humble-depthimage-to-laserscan \
    ros-humble-robot-localization \
    ros-humble-rtabmap-slam ros-humble-rtabmap-sync \
    ros-humble-rtabmap-util \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    python3-smbus python3-aiohttp python3-numpy python3-opencv

# pyrealsense2 must be built manually on Jetson; see OPERATIONS.md.
```

## Running

```bash
source ~/tsi_isaac_ws/install/setup.bash
ros2 launch tsi_isaac_bringup full.launch.py
# phone -> http://<robot-ip>:8080/
```

See `OPERATIONS.md` for the full SSH-only ops guide.

## Per-package summary

### tsi_isaac_base
- `control_node`   — `/cmd_vel` -> `/motor_targets`
- `driver_node`    — `/motor_targets` -> I²C PWM (closed loop)
- `odometry_node`  — `/motor_encoders` -> `/odom`
- `verify_motors`  — standalone PWM-vs-rate sanity test

### tsi_isaac_arm
- `arm_node` — `/arm/cmd` (String) -> RoArm serial JSON.
  Headless under `ros2 launch`; interactive keyboard mode under a TTY.
  Polls the firmware for joint angles and publishes them on
  `/arm/joint_states` so the URDF's wrist-mounted-camera TF tracks
  the real arm. `mapping_home` command sends the arm to the
  URDF-aligned SLAM pose.

### tsi_isaac_perception
- `camera_node` — L515 -> `/camera/color`, `/camera/depth` (RELIABLE),
  `/camera/{color,depth}/camera_info`, `/imu/data_raw`.

### tsi_isaac_nav
- `goal_bridge_node` — `/web/cancel_goal` -> NavigateToPose.cancel
- Launch files for Nav2, EKF (robot_localization), RTAB-Map
- Direct-launch nav2.launch.py bypasses `nav2_bringup`'s
  RewrittenYaml chain to keep parameter loading deterministic

### tsi_isaac_web
- `web_node` — HTTP/WS/MJPEG server on port 8080; robot-centred
  map view with tap-to-set goals

### tsi_isaac_description
- Meshless URDF (chassis + wheels + arm + camera)
- `joint_state_publisher` with arm pinned to mapping-home pose

### tsi_isaac_bringup
- `bringup.launch.py` — hardware only
- `full.launch.py`    — hardware + EKF + SLAM + Nav2
