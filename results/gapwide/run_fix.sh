#!/bin/bash
# Quiet sim check of the 23 Dec real-robot fix (cbc0371): #7 + planner radius = stat_safe, inflation 0.35@5,
# local inflation 0.25, commit BT. Compare with t7_s303/505 from run.sh. Headless, nice 19, 4 cores.
cd "$(dirname "$0")/../.."; O=results/gapwide
BT=$HOME/turtlebot3_ws_test2/install/tb3_predictive_nav/share/tb3_predictive_nav/config/navigate_to_pose_commit.xml
for seed in 303 505; do
  [ -f $O/t7fix_s$seed.csv ] && continue
  SIM_ARGS="seed:=$seed scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20 horizon_sec:=1.08 bt_xml:=$BT" \
  GOALS_FILE=config/gaps_sim_goals.yaml EVAL_ARGS="--collision-mode body" \
    nice -n 19 taskset -c 0-3 scripts/sim_quick_check.sh t7fix_s$seed $PWD/$O/t7_consistent.yaml 16 /tmp/tb3_quick_check > $O/t7fix_s$seed.log 2>&1
  cp /tmp/tb3_quick_check/t7fix_s$seed.csv $O/ 2>/dev/null
done
echo FIX_DONE >> $O/t7fix_done.txt
