#!/usr/bin/env bash
#
# start-stack.sh
# ==============
# Launches the full tsi_isaac stack for the tsi-isaac systemd
# service.
#
# Why this wrapper exists: a systemd service inherits NONE of an
# interactive shell's environment. ROS 2 needs several variables set
# explicitly or the stack comes up subtly broken -- e.g. nodes on a
# different ROS_DOMAIN_ID cannot see each other, and the wrong RMW
# implementation breaks discovery entirely. This script sets them,
# sources the workspace, and exec's the launch.
#
# ===========================================================
#  HOST-SPECIFIC SETTINGS -- EDIT THESE THREE BEFORE INSTALL
# ===========================================================

# Absolute path to the built workspace (the dir containing
# install/setup.bash). Confirmed from the dev shell as below; change
# if your workspace lives elsewhere.
TSI_WS="/home/jetson/tsi_isaac_ws"

# ROS domain ID. MUST match whatever the rest of your ROS 2 setup
# uses, or the stack's nodes will not see each other / external
# tools. If you never set one, ROS 2's default is 0 -- leave 0.
TSI_ROS_DOMAIN_ID="0"

# RMW implementation. The project uses CycloneDDS throughout; do not
# change this unless the whole project moves off Cyclone.
TSI_RMW="rmw_cyclonedds_cpp"

# ===========================================================
#  Below here should not need editing.
# ===========================================================

set -u

echo "start-stack: bringing up the tsi_isaac full stack"

# NOTE on `set -u`: it guards THIS script's own variables, but ROS 2's
# setup.bash files internally reference variables (AMENT_TRACE_SETUP_FILES
# and others) that are legitimately unset on first reference -- they are
# written expecting `set -u` is NOT active. So `set -u` is disabled
# around every `source` of a ROS file, then re-enabled afterwards.

# ROS 2 base.
if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "start-stack: ERROR /opt/ros/humble/setup.bash not found" >&2
    exit 1
fi
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u

# The workspace overlay.
if [ ! -f "${TSI_WS}/install/setup.bash" ]; then
    echo "start-stack: ERROR ${TSI_WS}/install/setup.bash not found" >&2
    echo "start-stack: has the workspace been built (colcon build)?" >&2
    exit 1
fi
set +u
# shellcheck disable=SC1091
source "${TSI_WS}/install/setup.bash"
set -u

# ROS environment.
export ROS_DOMAIN_ID="${TSI_ROS_DOMAIN_ID}"
export RMW_IMPLEMENTATION="${TSI_RMW}"

echo "start-stack: ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" \
     "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
echo "start-stack: workspace=${TSI_WS}"
echo "start-stack: exec ros2 launch tsi_isaac_bringup full.launch.py"

# exec so the launch process replaces this shell -- systemd then
# tracks the launch directly and Restart=on-failure works cleanly.
exec ros2 launch tsi_isaac_bringup full.launch.py
