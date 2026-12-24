#!/bin/bash
# Follow-up 3: milder costmaps (planner radius 0.12, inflation 0.35@5, local 0.25) with the ORIGINAL BT. Quiet.
cd "$(dirname "$0")/../.."; O=results/gapwide
for seed in 303 505; do
  [ -f $O/t7midold_s$seed.csv ] && continue
  SIM_ARGS="seed:=$seed scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20 horizon_sec:=1.08" \
  GOALS_FILE=config/gaps_sim_goals.yaml EVAL_ARGS="--collision-mode body" \
    nice -n 19 taskset -c 0-3 scripts/sim_quick_check.sh t7midold_s$seed $PWD/$O/t7_mid.yaml 16 /tmp/tb3_quick_check > $O/t7midold_s$seed.log 2>&1
  cp /tmp/tb3_quick_check/t7midold_s$seed.csv $O/ 2>/dev/null
done
echo FIX3_DONE >> $O/t7fix3_done.txt
