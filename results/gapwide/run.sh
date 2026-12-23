#!/bin/bash
# Wide-gap comparison (0.40 / 0.45 m gaps), collisions = true body contact (Gazebo ground truth).
# Quiet: one headless sim at a time, 4 CPU cores, lowest priority. 4 configs x seeds 303/505 x 16 goals.
cd /home/ayan/turtlebot3_ws_test2/src/tb3_predictive_nav
O=results/gapwide; T=results/tune/tune_v3
run() {  # name params horizon
  for seed in 303 505; do
    [ -f $O/$1_s$seed.csv ] && continue
    SIM_ARGS="seed:=$seed scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20 horizon_sec:=$3" \
    GOALS_FILE=$PWD/config/gaps_sim_goals.yaml EVAL_ARGS="--collision-mode body" \
      nice -n 19 taskset -c 0-3 scripts/sim_quick_check.sh $1_s$seed $PWD/$2 16 /tmp/tb3_quick_check > $O/$1_s$seed.log 2>&1
    cp /tmp/tb3_quick_check/$1_s$seed.csv $O/ 2>/dev/null
  done
}
run default   $T/trial_000/params.yaml 2.0
run t7        $T/trial_007/params.yaml 1.08
run t27       $T/trial_027/params.yaml 2.016
run t7_narrow $O/t7_centred_narrow.yaml 1.08
python3 - <<'PY' > $O/summary.txt
import csv, glob
for n in ['default', 't7', 't27', 't7_narrow']:
    r = []
    for f in sorted(glob.glob(f'results/gapwide/{n}_s*.csv')): r += list(csv.DictReader(open(f)))
    if not r: continue
    s = sum(x['success'] == 'True' for x in r); c = sum(x['collision'] == 'True' for x in r)
    nm = sum(x['near_miss'] == 'True' for x in r)
    t = [float(x['elapsed_sec']) for x in r if x['success'] == 'True']
    print(f"{n:10s} n={len(r)} success {s} collision {c} timeout {len(r)-s-c} near_miss {nm} "
          f"mean_time {sum(t)/max(len(t),1):.1f}s")
PY
echo GAPWIDE_DONE >> $O/summary.txt
