#!/bin/bash
# Follow-up to run_fix.sh: isolate the commit BT (t7bt) and a milder planner radius 0.12 (t7mid). Quiet.
cd "$(dirname "$0")/../.."; O=results/gapwide
BT=$HOME/turtlebot3_ws_test2/install/tb3_predictive_nav/share/tb3_predictive_nav/config/navigate_to_pose_commit.xml
for cfg in "t7bt t7_btonly.yaml" "t7mid t7_mid.yaml"; do set -- $cfg
 for seed in 303 505; do
  [ -f $O/$1_s$seed.csv ] && continue
  SIM_ARGS="seed:=$seed scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20 horizon_sec:=1.08 bt_xml:=$BT" \
  GOALS_FILE=config/gaps_sim_goals.yaml EVAL_ARGS="--collision-mode body" \
    nice -n 19 taskset -c 0-3 scripts/sim_quick_check.sh $1_s$seed $PWD/$O/$2 16 /tmp/tb3_quick_check > $O/$1_s$seed.log 2>&1
  cp /tmp/tb3_quick_check/$1_s$seed.csv $O/ 2>/dev/null
 done
done
echo FIX2_DONE >> $O/t7fix2_done.txt
