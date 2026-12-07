# Week 6 Runbook — 2 s Prediction + Expiring Costmap Layer

**Week 6 Gate:**
1. Ghost predicted points vanish from `local_costmap` within **< 1.0 s** (`point_expiry_sec: 0.5`).
2. **10 simulated runs finish** cleanly with MPPI + Prediction.
3. Freeze one git tag/commit (`git tag week7-frozen`) for all Week 7 experiments.

**Fallback:** Drop prediction; study becomes DWB vs MPPI.

---

## 1. Test Ghost-Point Expiry (< 1.0 s Gate)
**Terminal 1** (arena + MPPI with `PredictedObstaclesLayer`, `num_obstacles:=0` so no real obstacle overlaps test cell):
```bash
ros2 launch tb3_predictive_nav week3_sim.launch.py scenario:=moving num_obstacles:=0 params_file:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/nav2_mppi_pred.yaml
```
**Terminal 2** (injects a synthetic predicted point, confirms cost > 50, stops publishing, measures exact vanish time):
```bash
ros2 run tb3_predictive_nav test_ghost_expiry --ros-args -p use_sim_time:=true
```
Expected: `vanished to 0 in ~0.55–0.70 s` → **PASSED (< 1.0 s)**.

---

## 2. Test MPPI + Prediction on 10 Simulated Runs (A/B vs Week 3 Reactive MPPI!)
**Terminal 1** (exact same scenario/seed as Week 3 reactive MPPI's 8/10 run, now WITH 2 s prediction!):
```bash
ros2 launch tb3_predictive_nav week6_pred.launch.py scenario:=moving num_obstacles:=3 seed:=42 mode:=patrol
```
*(In RViz, add `MarkerArray` → `/predicted_obstacles/markers` to watch the purple 2 s predicted trajectories appear in `local_costmap`!)*

**Terminal 2:**
```bash
ros2 run tb3_predictive_nav goal_evaluator --ros-args -p use_sim_time:=true
```

---

## 3. Real Robot Tuning (at least 2 sessions)
On the Pi: `ros2 launch turtlebot3_bringup robot.launch.py`  
On the Laptop:
```bash
ros2 launch tb3_predictive_nav real_predictive_nav.launch.py map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml
```
Set `2D Pose Estimate` in RViz and test pulling a box by string across the robot's path.
