#!/bin/bash
# tune_v3: real-robot config, unknown environments (walls-only map), 'fast' score. 2 workers, then
# held-out validation of the default + top 3 on obstacle seeds 303 / 505.
cd /home/ayan/turtlebot3_ws_test2/src/tb3_predictive_nav
source /opt/ros/humble/setup.bash; source /home/ayan/turtlebot3_ws_test2/install/setup.bash
D=results/tune/tune_v3
python3 scripts/tune_nav.py --study tune_v3 --v3 --bench-seeds 1001 --trials 14 --worker 0 >> $D/worker0.log 2>&1 &
sleep 60
python3 scripts/tune_nav.py --study tune_v3 --v3 --bench-seeds 1001 --trials 14 --worker 1 >> $D/worker1.log 2>&1 &
wait
python3 scripts/tune_nav.py --study tune_v3 --v3 --bench-seeds 303 505 --validate 3 --worker 0 > $D/validate.log 2>&1
echo CHAIN_DONE >> $D/validate.log
