#!/usr/bin/env bash
# Record real LiDAR + odom + TF bag with a moving box for Week 4/5 detector & tracker work at home.
# Usage: bash scripts/record_real_lidar.sh [tag]
set -euo pipefail

TAG="${1:-moving_box}"
TS="$(date +%Y%m%d_%H%M%S)"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # this copy of tb3_predictive_nav
BAG_DIR="$PKG_DIR/bags/${TAG}_${TS}"
mkdir -p "$(dirname "$BAG_DIR")"

echo "Recording /scan /odom /tf /tf_static /cmd_vel -> $BAG_DIR"
echo "Pull the box smoothly past the Burger along a straight line (repeat 3-5 passes)."
echo "Press Ctrl+C to stop recording."

ros2 bag record -o "$BAG_DIR" \
  /scan \
  /odom \
  /tf \
  /tf_static \
  /cmd_vel
