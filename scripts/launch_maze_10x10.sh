#!/usr/bin/env bash
# Launch the 10x10 m maze simulation (Gazebo + RViz + Nav2, >= 1.51 m passages).
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

# Kill any leftover zombie gzserver/gzclient from an earlier run (otherwise gzclient
# attaches to the old 3x3 world instead of loading maze_10x10.world!)
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
sleep 0.5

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

fastdds shm clean >/dev/null 2>&1 || true

exec ros2 launch tb3_predictive_nav week6_pred.launch.py \
    scenario:=maze_10x10 num_obstacles:=0 gui:=true rviz:=true "$@"
