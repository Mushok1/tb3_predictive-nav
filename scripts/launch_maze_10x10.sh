#!/usr/bin/env bash
# Launch the 10x10 m maze simulation (Gazebo + RViz + Nav2, 0.74-0.88 m passages).
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

# Kill any leftover zombie gzserver/gzclient from an earlier run
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
sleep 0.5

# Inside VirtualBox (no NVIDIA GPU), NVIDIA PRIME offload vars from ~/.bashrc can break
# gzclient/RViz OpenGL rendering and sensor ray visuals.
if [ ! -e /dev/nvidia0 ]; then
    unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME
fi

# Critical: ~/.bashrc may set FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_peers.xml, whose
# initialPeersList disables multicast and caps discovery to the first 4 participants per host
# (causing spawn_entity, RViz, or Nav2 nodes to silently miss /spawn_entity, /scan, or /tf!).
unset FASTRTPS_DEFAULT_PROFILES_FILE

source /opt/ros/humble/setup.bash
if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
fi
source "$WS_DIR/install/setup.bash"

# Re-add TurtleBot3 Gazebo models AFTER /usr/share/gazebo/setup.sh (which overwrites GAZEBO_MODEL_PATH)
TB3_MODELS="$WS_DIR/install/turtlebot3_gazebo/share/turtlebot3_gazebo/models"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:+$GAZEBO_MODEL_PATH:}$TB3_MODELS"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

ros2 daemon stop >/dev/null 2>&1 || true
fastdds shm clean >/dev/null 2>&1 || true

exec ros2 launch tb3_predictive_nav week6_pred.launch.py \
    scenario:=maze_10x10 num_obstacles:=0 gui:=true rviz:=true "$@"
