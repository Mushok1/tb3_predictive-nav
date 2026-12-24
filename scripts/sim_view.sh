#!/bin/bash
# Watch a tune_v3 candidate in Gazebo + RViz, in the same arenas as the tuning (isolated ROS domain 77,
# own Gazebo port; never reaches the real robot). The goal evaluator then drives the robot through the
# arena's goals and writes results/gui_tests/<cand>_<arena>_s<seed>.csv.
#   scripts/sim_view.sh <candidate: default|7|27|...> <arena: gaps|gaps_wide|clutter> [seed=303] [goals=16]
# Env EXTRA_LAUNCH=<launch args> is appended to the sim launch.
# Env PARAMS_OVERRIDE=<yaml> uses another params file (relative to the package) with that candidate's horizon.
# Stop with Ctrl+C (or close and run scripts/sim_view.sh stop).
cd "$(dirname "$0")/.." || exit 1
PKG=$PWD
source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws_test2/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:11422
unset FASTRTPS_DEFAULT_PROFILES_FILE

stop_sim() {
  for pid in $(ls /proc | grep -E '^[0-9]+$'); do
    tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=77" || continue
    [ "$pid" = "$$" ] && continue
    case "$(cat /proc/$pid/comm 2>/dev/null)" in bash|sh) continue;; esac
    kill -9 "$pid" 2>/dev/null
  done 2>/dev/null
}
[ "$1" = stop ] && { stop_sim; echo stopped; exit 0; }

CAND=${1:?candidate (default or trial number)}; ARENA=${2:?arena gaps|clutter}; SEED=${3:-303}; GOALS=${4:-16}
D=results/tune/tune_v3
if [ "$CAND" = default ]; then
  PARAMS=$D/trial_000/params.yaml; HORIZON=2.0
else
  PARAMS=$(printf "$D/trial_%03d/params.yaml" "$CAND")
  HORIZON=$(python3 -c "
import optuna; optuna.logging.set_verbosity(40)
s=optuna.load_study(study_name='tune_v3', storage='sqlite:///$D/study.db')
print(s.trials[$CAND].params['horizon_sec'])")
fi
[ -n "$PARAMS_OVERRIDE" ] && PARAMS=$PARAMS_OVERRIDE
[ -f "$PARAMS" ] || { echo "no params file $PARAMS"; exit 1; }

case "$ARENA" in
  gaps)    SIM="scenario:=both world:=arena_gaps.world map:=walls_only world_preset:=gaps num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20"
           GOAL_ARGS=(--goals "$PKG/config/gaps_sim_goals.yaml");;
  gaps_wide) SIM="scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20"
           GOAL_ARGS=(--goals "$PKG/config/gaps_sim_goals.yaml" --collision-mode body);;
  clutter) SIM="scenario:=both map:=walls_only num_obstacles:=4 mode:=bounce min_speed:=0.08 max_speed:=0.20"
           GOAL_ARGS=();;
  *) echo "arena must be gaps, gaps_wide or clutter"; exit 1;;
esac

stop_sim
mkdir -p results/gui_tests /tmp/tb3_quick_check
TAG=${CAND}_${ARENA}_s${SEED}
L=/tmp/tb3_quick_check/view_$TAG.log
echo "candidate $CAND ($PARAMS, horizon $HORIZON s), arena $ARENA, seed $SEED"
trap 'echo; echo stopping...; stop_sim; exit 0' INT TERM
setsid ros2 launch tb3_predictive_nav week6_pred.launch.py gui:=true rviz:=true seed:=$SEED $SIM \
  params_file:="$PKG/$PARAMS" horizon_sec:=$HORIZON $EXTRA_LAUNCH > "$L" 2>&1 &
t=0; until [ "$(grep -c 'Managed nodes are active' "$L")" -ge 2 ] || [ $t -gt 180 ]; do sleep 2; t=$((t+2)); done
[ $t -gt 180 ] && { echo "sim did not come up, see $L"; stop_sim; exit 1; }
sleep 5
echo "running $GOALS goals (60 s timeout each)..."
ros2 run tb3_predictive_nav goal_evaluator "${GOAL_ARGS[@]}" --num-trials "$GOALS" --timeout 60 \
  --out "results/gui_tests/$TAG.csv" --ros-args -p use_sim_time:=true 2>&1 | grep -E "Summary|Goal|SUCCESS|COLLISION|TIMEOUT"
echo "done; results/gui_tests/$TAG.csv. The sim stays open; Ctrl+C or 'scripts/sim_view.sh stop' closes it."
wait
