#!/bin/bash
# 26 Dec: walls / boxes mistaken for moving obstacles. Same settings (t7_mid_fast) with the old detector
# (as installed before this run), then the new one. Quiet: headless, one sim, nice 19, 4 cores.
cd "$(dirname "$0")/../.."; O=results/gapwide; T=/tmp/tb3_quick_check; mkdir -p $T
source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws_test2/install/setup.bash
run() {  # tag seed
  [ -f $O/$1_s$2.csv ] && return
  ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 nice -n 19 taskset -c 0-3 python3 $O/record_tracks.py $PWD/$O/$1_s$2_tracks.json > /dev/null 2>&1 &
  SIM_ARGS="seed:=$2 scenario:=both world:=arena_gaps_wide.world map:=walls_only world_preset:=gaps_wide num_obstacles:=2 mode:=patrol min_speed:=0.08 max_speed:=0.20 horizon_sec:=1.08" \
  GOALS_FILE=config/gaps_sim_goals.yaml EVAL_ARGS="--collision-mode body" \
    nice -n 19 taskset -c 0-3 scripts/sim_quick_check.sh $1_s$2 $PWD/$O/t7_mid_fast.yaml 16 $T > $O/$1_s$2.log 2>&1
  L=$T/$1_s$2.log
  echo "plan failures $(grep -c 'failed to create plan' $L) | no progress $(grep -c 'Failed to make progress' $L) | no valid motion $(grep -c 'Optimizer fail' $L)" >> $O/$1_s$2.log
  cp $T/$1_s$2.csv $O/ 2>/dev/null
}
run wallold 505
(cd ~/turtlebot3_ws_test2 && nice -n 19 taskset -c 0-3 colcon build --packages-select tb3_predictive_nav > $T/build_walls.log 2>&1)
grep -q "def compare_with_past" $(find ~/turtlebot3_ws_test2/install/tb3_predictive_nav -name obstacle_detector.py | head -1) || { echo BUILD_PROBLEM > $O/walls_done.txt; exit 1; }
run wallnew 303
run wallnew 505
echo WALLS_DONE > $O/walls_done.txt
