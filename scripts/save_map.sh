#!/usr/bin/env bash
# Save current SLAM map into tb3_predictive_nav/maps/<map_name>
# Usage: bash scripts/save_map.sh real_arena
set -euo pipefail

MAP_NAME="${1:-arena_slam}"
MAP_DIR="$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps"
mkdir -p "$MAP_DIR"

ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/$MAP_NAME"
echo "Saved: $MAP_DIR/$MAP_NAME.yaml and $MAP_DIR/$MAP_NAME.pgm"
