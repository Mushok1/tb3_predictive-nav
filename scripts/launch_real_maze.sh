#!/usr/bin/env bash
# Launch the REAL TurtleBot3 Burger with our sim-to-real tuned maze MPPI parameters
# (config/nav2_mppi_maze_real.yaml). Pi runs `turtlebot3_bringup robot.launch.py` only.
#
# Usage:
#   bash scripts/launch_real_maze.sh                       # live Cartographer SLAM (no preloaded map)
#   bash scripts/launch_real_maze.sh slam:=false map:=...  # saved map + AMCL
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

if [ ! -e /dev/nvidia0 ]; then
    unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME
fi

# Use default Fast DDS multicast (per Section 5.3 of new_laptop_setup.pdf)
unset FASTRTPS_DEFAULT_PROFILES_FILE

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"
export LDS_MODEL="${LDS_MODEL:-LDS-02}"

if [ -z "${DISPLAY:-}" ]; then
    sock=$(ls /tmp/.X11-unix 2>/dev/null | head -n 1 || true)
    [ -n "$sock" ] && export DISPLAY=":${sock#X}"
fi
export QT_QPA_PLATFORM=xcb

ros2 daemon stop >/dev/null 2>&1 || true
bash -c 'fastdds shm clean' >/dev/null 2>&1 || true

exec ros2 launch tb3_predictive_nav real_predictive_nav.launch.py \
    params_file:="$PKG_DIR/config/nav2_mppi_maze_real.yaml" \
    slam:=true \
    rviz:=true \
    "$@"
