#!/usr/bin/env bash
# Launch the static-only obstacle maze simulation (Gazebo + RViz + Nav2, zero moving obstacles).
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

source /opt/ros/humble/setup.bash
if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
fi
source "$WS_DIR/install/setup.bash"

export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

exec ros2 launch tb3_predictive_nav week6_pred.launch.py \
    scenario:=static_maze num_obstacles:=0 gui:=true rviz:=true "$@"
