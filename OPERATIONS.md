# Operations Guide — SSH-only

This guide assumes only SSH access to the robot. No on-robot GUI
needed: the phone web UI handles everything visual.

## Glossary

- **Robot user.** A non-root account on the Jetson. Must be in the
  `i2c`, `dialout`, `video`, and `plugdev` groups.
- **AP.** The phone's Wi-Fi hotspot is the access point; the Jetson
  connects to it. Both your laptop (for SSH) and the phone (for the
  web UI) sit on the same AP.
- **Pane.** One shell. We use **tmux** so the whole stack lives
  inside a single SSH session that survives disconnect.

## Network setup (do once)

```bash
ip -4 addr show | grep -A1 wlan0 | head    # find the Jetson's IP
```

Use that IP twice:
- Phone browser -> `http://<robot-ip>:8080/`
- Laptop       -> `ssh user@<robot-ip>`

Set up SSH keys so you don't type a password every reconnect.

## Starting the stack

The simple path is one tmux session, one launch:

```bash
ssh user@<robot-ip>
tmux new -s isaac
# inside tmux:
source /opt/ros/humble/setup.bash
source ~/tsi_isaac_ws/install/setup.bash
ros2 launch tsi_isaac_bringup full.launch.py
```

`full.launch.py` brings up:
- `tsi_isaac_base`         (control_node, driver_node, odometry_node)
- `tsi_isaac_arm`          (arm_node)
- `tsi_isaac_perception`   (camera_node)
- `tsi_isaac_description`  (robot_state_publisher + joint_state_publisher)
- `tsi_isaac_web`          (web_node, port 8080)
- `tsi_isaac_nav`          (depthimage_to_laserscan, EKF, RTAB-Map,
                            Nav2 stack, goal_bridge_node)

Wait ~30 seconds for everything to settle. You should see
"Managed nodes are active" from `lifecycle_manager_navigation`.

Detach from tmux with `Ctrl-b d`. Reattach later with
`tmux attach -t isaac`.

### Layered launch (better for debugging)

```bash
# Pane 1 — hardware
ros2 launch tsi_isaac_bringup bringup.launch.py

# Pane 2 — EKF
ros2 launch tsi_isaac_nav ekf.launch.py

# Pane 3 — SLAM
ros2 launch tsi_isaac_nav rtabmap.launch.py

# Pane 4 — Nav2
ros2 launch tsi_isaac_nav nav2.launch.py

# Pane 5 — diagnostics (`ros2 topic hz` etc.)
```

### Hardware-only (no Nav2)

```bash
ros2 launch tsi_isaac_bringup bringup.launch.py
```

Phone goes to `http://<robot-ip>:8080/`. Map tab will say
"waiting for map…" forever (no SLAM); use Color / Depth tabs.

## Driving

### From the phone (recommended)

1. Phone in landscape mode, browser to `http://<robot-ip>:8080/`.
2. **Drive the base.** Left joystick — push to translate, switch
   to `Rotate` mode for spin steering.
3. **Move the arm.** Right D-pad nudges the end-effector in XYZ.
4. **Set a Nav2 goal.** Tap the **Map** tab. The robot triangle
   sits at viewport centre and the map grows around it. Single-tap
   a free cell to send a goal at the robot's current heading;
   press-and-drag to set position + heading. The active goal is
   marked with a teal flag; the robot's path is traced as it
   moves. The flag disappears on arrival or STOP.
5. **STOP.** Tap the red **STOP** button (bottom-right). This
   cancels the active Nav2 goal AND zeros `/cmd_vel` immediately
   (replaces the older "Cancel" button which only cancelled the
   action and let the robot keep moving for up to half a second).
6. **Clear the path trace.** Tap **Clear Trace** in the footer.
   The trace persists across multiple goals until cleared.
7. **Clear the map.** Tap **Clear Map** (right side, red) twice
   to confirm. Wipes the SLAM database in place via
   `/rtabmap/reset`.
8. **Errors.** A console icon (red exclamation mark) appears in
   the footer when an ERROR-level log lands. Tap it to open a
   slide-up panel showing recent entries. A toggle inside the
   panel lets you also see WARN-level messages.
9. **Depth scale.** In the DEPTH view, a vertical metric color
   scale appears on the right. Top = near (blue), bottom = far
   (red), labelled in metres based on the camera_node's
   `depth_clip_far_mm` parameter.

### From the command line

```bash
# Drive forward at 0.1 m/s:
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.1}}'

# Stop:
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'

# Send a Nav2 goal:
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
    '{header: {frame_id: "map"}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}'

# STOP (cancel goal + zero cmd_vel immediately, as the UI's STOP button does):
ros2 topic pub --once /web/cancel_goal std_msgs/msg/String '{data: "cancel"}'
ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist '{}' &
sleep 0.5 ; kill %1

# Move the arm to a SLAM-aligned pose (matches the URDF's claimed pose):
ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "mapping_home"}'
ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "cart:x+"}'
ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "torque_off"}'
```

## Mapping

### Pre-mapping checklist

1. **Park the arm at "mapping home"** so the camera points forward
   and matches the URDF-claimed pose:
   ```bash
   ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "mapping_home"}'
   ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "torque_on"}'
   ```
   The `mapping_home` command sends the arm to the pose hard-coded
   as `HOME_MAPPING_RAD` in tsi_isaac_arm/arm_node.py, which must
   match the `zeros:` block in tsi_isaac_description/config/
   joint_states.yaml so the URDF's camera_link TF is geometrically
   correct. Check the DEPTH view: the gripper should sit at the
   bottom-centre of the frame and the rest should show the
   forward environment.

2. **Wipe the RTAB-Map database if remapping the same area:**
   - From the phone UI: tap the **Clear Map** button (right side,
     red) twice (first tap arms, second tap confirms). This calls
     `/rtabmap/reset` and clears the local trace.
   - Or from the shell: stop the launch, `rm ~/.ros/rtabmap.db`,
     and relaunch.

### Saving a map

After driving around enough to populate the SLAM map:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/livingroom
ls ~/maps   # livingroom.pgm + livingroom.yaml
```

Note: this saves the Nav2-published `/map`. RTAB-Map keeps its own
database at `~/.ros/rtabmap.db` — that's separate and survives
reboots unless deleted manually.

### Loading a saved map (no SLAM)

```bash
ros2 launch tsi_isaac_bringup full.launch.py \
    slam_backend:=none \
    map:=$HOME/maps/livingroom.yaml
```

This runs AMCL with the saved map instead of RTAB-Map. Set the
robot's initial pose:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: "map"},
    pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0},
                  orientation: {w: 1.0}},
           covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0,
                        0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.07]}}'
```

## Arm-mounted camera + SLAM

The L515 sits on the arm's wrist, so moving the arm moves the camera.
The system handles this through two mechanisms:

**1. Live arm joint feedback.** `arm_node` polls the RoArm firmware
for joint angles (`CMD_SERVO_RAD_FEEDBACK`, default 30 Hz) and
publishes them on `/arm/joint_states`. `joint_state_publisher`
merges that into `/joint_states`, so `robot_state_publisher`
computes a live `base_link -> camera_link` TF that tracks the real
arm. When the arm moves, the camera's TF moves with it.

Tune the poll rate with the `joint_feedback_hz` parameter on
`arm_node` (default 30; drop to 10 if the 115200-baud serial link
shows strain — symptoms are jerky teleop or malformed-JSON
warnings in the console). Set 0 to disable feedback entirely, in
which case the TF falls back to the static `zeros` pose in
`joint_states.yaml`.

Verify feedback is flowing:
```bash
ros2 topic hz /arm/joint_states          # ~30 Hz
ros2 topic echo /arm/joint_states --once
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
# Move the arm via the web UI; the tf2_echo output should change.
```

**2. Visual + wheel odometry fusion (planned).** Even with a
correct camera TF, RTAB-Map's "add a new map node" trigger keys
off base motion only — sweeping the camera with the arm while the
base is still won't add nodes. The fix is RGB-D visual odometry
fused with wheel odometry in the EKF, so camera motion (from base
OR arm) drives mapping. This is the next milestone; until it
lands, drive the base to map new areas rather than relying on
arm sweeps alone.

If you `joint_feedback_hz:=0` (no live feedback), the arm is
effectively pinned at the `joint_states.yaml` pose — send the real
arm to `mapping_home` before mapping so the static TF matches.

## Diagnostics

### Health check after launch

```bash
ros2 topic list | grep -E '/(cmd_vel|odom|map|scan|goal_pose|tf|imu/data_raw|camera/depth|camera/depth/camera_info)$'

ros2 topic hz /odom              # ~30 Hz
ros2 topic hz /odometry/filtered # ~30 Hz (EKF output)
ros2 topic hz /imu/data_raw      # ~200 Hz
ros2 topic hz /camera/depth      # ~25-30 Hz
ros2 topic hz /scan              # ~25-30 Hz
ros2 topic hz /motor_encoders    # 100 Hz
ros2 topic hz /arm/joint_states  # ~30 Hz (arm feedback; 0 if joint_feedback_hz:=0)
ros2 topic hz /joint_states      # ~30 Hz (joint_state_publisher merged output)

ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```

### Verify motor closed loop

After install or any motor maintenance, lift the robot and run:

```bash
ros2 run tsi_isaac_base verify_motors
```

This drives each wheel at three target speeds (low, mid, high) and
reports measured-vs-commanded delta. > 25% error suggests the
calibration tables in `tsi_isaac_base/motor_calib.py` need a re-run.

### Watch the closed-loop in action

```bash
ros2 topic echo /motor_targets    # what control_node is asking for
ros2 topic echo /motor_pwm_debug  # what driver_node is sending
ros2 topic echo /motor_encoders   # what's actually happening
```

### Confirm Nav2 activation

```bash
ros2 lifecycle get /controller_server   # should say "active [3]"
ros2 param dump /controller_server 2>&1 | grep -E "critics|acc_lim_theta"
# Should show populated critics list and non-zero acc_lim values.
```

### Recording a bag

```bash
mkdir -p ~/bags && cd ~/bags
ros2 bag record \
    /tf /tf_static /odom /odometry/filtered /imu/data_raw \
    /motor_targets /motor_pwm_debug /motor_encoders \
    /scan /map /goal_pose \
    -o run_$(date +%Y%m%d_%H%M)
```

## Stopping

```bash
# Stop one launch: Ctrl-C in its pane
# Stop the whole tmux session:
tmux kill-session -t isaac

# Emergency stop the base only:
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
# (driver's watchdog times out after 0.5 s)

# Release arm torque (move by hand):
ros2 topic pub --once /arm/cmd std_msgs/msg/String '{data: "torque_off"}'
```

## Common gotchas

- **`stty sane`** if the terminal goes raw after Ctrl-C.
- **port 8080 already in use:** `pkill -f tsi_isaac` then relaunch.
- **L515 reports busy:** another process holds it. Same `pkill`,
  or replug if a zombie is stuck.
- **`Robot is out of bounds of costmap`:** confirm the rolling-window
  global costmap fix is in place. Check
  `~/tsi_isaac_ws/install/tsi_isaac_nav/share/tsi_isaac_nav/config/nav2_params.yaml`
  for `rolling_window: true` under `global_costmap`. If missing,
  re-`colcon build --packages-select tsi_isaac_nav`.
- **Map empty after driving:** check `ros2 topic hz /scan` first.
  If 0 Hz, the depth pipeline isn't producing scans — usually a
  CameraInfo issue. If non-zero but `/map` empty, check
  `/mapData` for node count (`ros2 topic echo /mapData --once |
  grep -c "id:"`) — if it's growing, mapping IS happening, just
  visualisation is lagging. If node count stays constant, the
  camera probably can't extract enough features (lighting, blank
  walls, or the arm dominating the frame).
- **EKF doesn't activate, controller_server fails:** check `ros2 node
  list | grep ekf`. If silent, look at
  `~/.ros/log/<latest>/ekf_filter_node*-stderr.log`. The most
  common failure is a YAML parse error from mixed int/float in
  the process_noise_covariance matrix; all numeric zeros must be
  written as `0.0`, not bare `0`.
