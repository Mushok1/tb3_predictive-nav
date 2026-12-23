#!/bin/bash
# Quick headless sim check of a params file (isolated ROS domain 77, own Gazebo port; never reaches
# the real robot). Dense arena: static boxes + 5 bouncing cylinders, seed 909.
#   scripts/sim_quick_check.sh <tag> <params_file> [goals=3] [out_dir=/tmp/tb3_quick_check]
# Env overrides: SIM_ARGS (launch args replacing the default arena args), GOALS_FILE (evaluator --goals),
# EVAL_ARGS (extra goal_evaluator args, e.g. "--collision-mode body")
# Prints the goal summary, missed control cycles and safety-filter override lines; logs in out_dir.
TAG=${1:?tag}; PARAMS=${2:?params_file}; GOALS=${3:-3}; OUT=${4:-/tmp/tb3_quick_check}
mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws_test2/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:11422
unset FASTRTPS_DEFAULT_PROFILES_FILE
L=$OUT/$TAG.log
SIM_ARGS=${SIM_ARGS:-"scenario:=both num_obstacles:=5 mode:=bounce min_speed:=0.08 max_speed:=0.20 seed:=909"}
GOAL_ARGS=(); [ -n "$GOALS_FILE" ] && GOAL_ARGS=(--goals "$GOALS_FILE")
setsid ros2 launch tb3_predictive_nav week6_pred.launch.py gui:=false rviz:=false $SIM_ARGS \
  params_file:="$PARAMS" > "$L" 2>&1 &
LP=$!
t=0; until [ "$(grep -c 'Managed nodes are active' "$L")" -ge 2 ] || [ $t -gt 150 ]; do sleep 2; t=$((t+2)); done
sleep 5
timeout $((GOALS * 90)) ros2 run tb3_predictive_nav goal_evaluator "${GOAL_ARGS[@]}" --num-trials "$GOALS" --timeout 60 $EVAL_ARGS \
  --out "$OUT/$TAG.csv" --ros-args -p use_sim_time:=true 2>&1 | grep Summary
kill -INT -$LP 2>/dev/null; sleep 8; kill -9 -$LP 2>/dev/null
# anything left in domain 77 (only this script's sim)
for pid in $(ls /proc | grep -E '^[0-9]+$'); do
  tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=77" || continue
  case "$(cat /proc/$pid/comm 2>/dev/null)" in bash|sh) continue;; esac
  kill -9 "$pid" 2>/dev/null
done 2>/dev/null
echo "missed control cycles: $(grep -c 'Control loop missed' "$L")"
echo "filter override windows: $(grep -c '\[filter\]' "$L")"
grep '\[filter\]' "$L" | sed -E 's/.*\[filter\]/[filter]/' | head -5
