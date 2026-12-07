# Week 5 Runbook — Nearest-Neighbour + Kalman Filter Tracking & 20-Trial CSV Gate

**Week 5 Gate:**
1. Simulated velocity error **< 0.05 m/s**
2. **20 unattended trials** produce a valid CSV

**Fallback:** One moving obstacle only (`num_obstacles:=1`).

---

## 1. Test Velocity Error in Simulation (< 0.05 m/s Gate)
**Terminal 1** (fixed boxes + 3 patrolling cylinders + detector + Kalman tracker):
```bash
ros2 launch tb3_predictive_nav week5_track.launch.py scenario:=both num_obstacles:=3 mode:=patrol
```
*(In RViz, add `MarkerArray` → `/tracked_obstacles/markers` to see orange cylinders + yellow 2 s velocity arrows!)*

**Terminal 2** (grade velocity error against ground truth over 100 samples):
```bash
ros2 run tb3_predictive_nav eval_tracker_velocity --samples 100 --ros-args -p use_sim_time:=true
```

---

## 2. Test 20 Unattended Trials CSV Gate
With Terminal 1 running (or headless `gui:=false rviz:=false` for speed):
```bash
ros2 run tb3_predictive_nav goal_evaluator --num-trials 20 --ros-args -p use_sim_time:=true
```

---

## 3. Test Tracker on Recorded Real LiDAR Bag (at Home)
**Terminal 1:**
```bash
ros2 launch tb3_predictive_nav bag_tracker.launch.py max_scan_range:=2.2
```
**Terminal 2:**
```bash
ros2 bag play ~/turtlebot3_ws/src/tb3_predictive_nav/bags/<your_bag_folder> --clock --loop
```
In RViz: set Fixed Frame to `odom`, add `LaserScan` (`/scan`) and `MarkerArray` (`/tracked_obstacles/markers`).
