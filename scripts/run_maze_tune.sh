#!/usr/bin/env bash
# Self-running headless tuner launcher for the 10x10 m static maze.
#
# Examples:
#   bash scripts/run_maze_tune.sh --hours 4                 # run for 4 hours
#   bash scripts/run_maze_tune.sh --trials 25               # run 25 trials
#   bash scripts/run_maze_tune.sh --hours 8 --trials 80     # stop at whichever hits first
#   bash scripts/run_maze_tune.sh                           # run continuously until Ctrl+C
#   bash scripts/run_maze_tune.sh --validate 3              # test top 3 + baseline on unseen maze legs
#   bash scripts/run_maze_tune.sh --summary                 # print best trials & export best_params.yaml
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

# VirtualBox GPU/GLX safety
if [ ! -e /dev/nvidia0 ]; then
    unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME
fi

# Prevent ~/fastdds_peers.xml from limiting ROS 2 discovery to 4 participants
unset FASTRTPS_DEFAULT_PROFILES_FILE

source /opt/ros/humble/setup.bash
if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
fi

# Ensure renamed executables like predictive_safety_filter in install/ are up to date
SRC_SF="$PKG_DIR/tb3_predictive_nav/predictive_safety_filter.py"
INST_SF="$WS_DIR/install/tb3_predictive_nav/lib/tb3_predictive_nav/predictive_safety_filter"
if [ -f "$SRC_SF" ] && { [ ! -f "$INST_SF" ] || ! cmp -s "$SRC_SF" "$INST_SF"; }; then
    echo "[run_maze_tune] Rebuilding tb3_predictive_nav so installed safety filter is up to date..."
    (cd "$WS_DIR" && colcon build --packages-select tb3_predictive_nav --symlink-install)
fi

source "$WS_DIR/install/setup.bash"

# Re-add TurtleBot3 Gazebo models AFTER /usr/share/gazebo/setup.sh
TB3_MODELS="$WS_DIR/install/turtlebot3_gazebo/share/turtlebot3_gazebo/models"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:+$GAZEBO_MODEL_PATH:}$TB3_MODELS"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"
export ROS_LOCALHOST_ONLY=1

# Check Optuna availability before launching Gazebo
if ! python3 -c "import optuna" >/dev/null 2>&1; then
    echo "[run_maze_tune] Optuna is not installed yet. Run once:"
    echo "    python3 -m pip install --user optuna"
    exit 1
fi

ros2 daemon stop >/dev/null 2>&1 || true
fastdds shm clean >/dev/null 2>&1 || true

cd "$PKG_DIR"
exec python3 "$PKG_DIR/scripts/tune_maze_10x10.py" "$@"
