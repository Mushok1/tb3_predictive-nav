#!/usr/bin/env bash
# Continuous headless Optuna tuner for 35-40 cm tight corridors & sharp 90-deg turns.
# Runs until Ctrl+C (resumable SQLite study in results/tune/tight_35cm_v1/study.db).
#
# Examples:
#   bash scripts/run_tight_35cm_tune.sh               # run continuously until Ctrl+C
#   bash scripts/run_tight_35cm_tune.sh --summary     # print leaderboard & export best_real_params.yaml
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

if [ ! -e /dev/nvidia0 ]; then
    unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME
fi
unset FASTRTPS_DEFAULT_PROFILES_FILE

source /opt/ros/humble/setup.bash
if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
fi
source "$WS_DIR/install/setup.bash"

TB3_MODELS="$WS_DIR/install/turtlebot3_gazebo/share/turtlebot3_gazebo/models"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:+$GAZEBO_MODEL_PATH:}$TB3_MODELS"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"
export ROS_LOCALHOST_ONLY=1

cd "$PKG_DIR"
exec python3 "$PKG_DIR/scripts/tune_tight_35cm.py" "$@"
