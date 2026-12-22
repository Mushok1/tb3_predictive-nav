#!/bin/bash
# tune_v3: validation of the top 3 on seeds 303/505 (default and trial7 already done, skipped).
cd /home/ayan/turtlebot3_ws_test2/src/tb3_predictive_nav
source /opt/ros/humble/setup.bash; source /home/ayan/turtlebot3_ws_test2/install/setup.bash
D=results/tune/tune_v3
python3 scripts/tune_nav.py --study tune_v3 --v3 --bench-seeds 303 505 --validate 3 --worker 0 >> $D/validate.log 2>&1
echo CHAIN3_DONE >> $D/validate.log
