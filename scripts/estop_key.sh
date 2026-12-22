#!/usr/bin/env bash
# Launch keyboard E-STOP for the real TurtleBot3 Burger (ROS_DOMAIN_ID=30).
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_LOCALHOST_ONLY=0

exec python3 "$PKG_DIR/scripts/keyboard_estop.py"
