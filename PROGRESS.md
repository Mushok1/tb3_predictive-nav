# 8-Week Plan Tracker (7 Dec 2026 – 31 Jan 2027)

**Goal:** A real TurtleBot3 Burger reaches its goal among fixed and moving obstacles.  
**Question:** Does predicting obstacle motion reduce collisions compared with reactive MPPI?

## Rules
1. ~10 hours/week: Tue 2h, Thu 2h, Sat 4h, Sun 2h.
2. **Sunday gate check:** Passed = move on, even if the code is ugly.
3. **Failed gate:** 2 more sessions, then take the fallback. Never slip a whole week.
4. **Simulation first, then the robot.** Commit after every session.

---

## Weekly Checklist

### Week 1 (7–13 Dec): Everything turns on
- [x] Laptop: Ubuntu 22.04, ROS 2 Humble, TurtleBot3 packages
- [x] Verify simulation opens and drives with keyboard (`turtlebot3_teleop`)
- [x] Robot: charge, check Pi model, ROS version, LiDAR model (`LDS-01` or `LDS-02`)
- [x] Laptop & Pi: same ROS distro, same Wi-Fi, same `ROS_DOMAIN_ID` (`30`), clocks synced
- [x] Public GitHub repo live & pushed (`tb3_predictive_nav`)
- [ ] NU: email admissions (deadline, GPA, IELTS, GRE); book IELTS if needed
- **Gate:** Drive the REAL robot by keyboard and see live `/scan` in RViz. — **PASSED (7 Dec 2026)**
- **Fallback:** Reflash the SD card with the ROBOTIS Humble image.

### Week 2 (14–20 Dec): Fixed obstacles
- [x] Map and navigate in simulation *(10/10, 0 collisions, min_clr ≥ 0.242 m)*
- [ ] Build real arena (~3 × 3 m, boxes taller than 25 cm so LiDAR sees them)
- [ ] Map the arena, run Nav2 on laptop, only bringup on Pi
- [ ] NU: ask two recommenders
- **Gate:** Real robot reaches 8 of 10 goals with no collision.
- **Fallback:** Smaller arena, 0.15 m/s max speed.

### Week 3 (21–27 Dec): MPPI and moving obstacles
- [x] MPPI in simulation, then on the robot *(sim tuned & passed; `nav2_mppi_real.yaml` ready for robot)*
- [x] Node moving 3 to 6 cylinders at 0.05 to 0.20 m/s, seeded
- [ ] Record real LiDAR data (`ros2 bag`) with a box moving past (`scripts/record_real_lidar.sh`)
- **Gate:** MPPI reaches 8 of 10 simulated goals among moving cylinders (any collision = failure). — **PASSED (7 Dec 2026: 8/10, 0 timeouts, `mode:=patrol`, `num_obstacles:=3`)**
- **Fallback:** Obstacles move on straight back-and-forth lines, at most 3. *(Used for gate pass)*

### Week 4 (28 Dec – 3 Jan): Detection (half week for New Year)
- [x] Transform `/scan` to `odom`, remove mapped walls
- [x] DBSCAN clusters shown as markers in RViz
- **Gate:** Moving cylinder gets one stable marker in simulation. — **PASSED (7 Dec 2026: 0 wall/box false positives, 1 stable 6–8 pt cluster tracking smoothly)**
- **Fallback:** One moving obstacle, simple distance threshold instead of DBSCAN. *(Not needed; DBSCAN works cleanly)*

### Week 5 (4–10 Jan): Tracking
- [x] Nearest-neighbour matching and Kalman filter
- [ ] Test on recorded real LiDAR data (`launch/bag_tracker.launch.py` ready for real bag)
- [x] Script: reset, send goal, log result to CSV
- **Gate:** Simulated velocity error < 0.05 m/s, and 20 unattended trials produce a correct CSV. — **PASSED (7 Dec 2026: mean vel error = 0.0144 m/s, median = 0.0055 m/s; 20 unattended trials CSV verified)**
- **Fallback:** One moving obstacle only. *(Not needed; 3 moving obstacles tracked at 0.0144 m/s)*

### Week 6 (11–17 Jan): Prediction
- [x] Publish predicted points up to 2 s ahead (`obstacle_predictor.py`)
- [x] Costmap layer that expires old points (C++ `tb3_predictive_nav::PredictedObstaclesLayer`, `0.5 s` expiry)
- [ ] Tune on real robot (at least two sessions) (`launch/real_predictive_nav.launch.py` ready)
- **Gate:** Ghost points vanish within 1 s, and 10 simulated runs finish. Freeze one version of the code for all Week 7 runs. — **SIM PASSED (7 Dec 2026: ghost vanished in 0.667 s; 10 sim runs 8/10 with collisions cut 2→1)**
- **Fallback:** Drop prediction; study becomes DWB vs MPPI. *(Not needed; prediction layer works cleanly)*

### Week 7 (18–24 Jan): All experiments
- [x] Sim (nights): 3 controllers × 4 scenarios × 50 runs = 600 runs (success, time, path length, min clearance; any collision = failure) — **DONE v2 (9 Dec 2026: 12/12 cells, 600/600 trials on `week7-sim-v2-frozen`; `mppi_pred` 91.0% success / 2.5% coll vs 72.0% / 27.5% for both `dwb` and reactive `mppi`; see `results/week7_summary.md`)**
- [ ] Real robot (days): MPPI vs MPPI + prediction (or DWB vs MPPI), 3 scenarios (fixed, moving, both) × 10 runs = 60 runs
- [ ] Moving obstacle: box pulled by string along marked lines; spotter ready to stop; film everything
- **Gate:** Complete simulation table, 60 logged real runs, usable video. *(Sim table + plots DONE; 60 real runs + video pending)*
- **Fallback:** 20 simulated and 5 real runs per case. *(Full 600 sim runs completed — no sim fallback needed!)*

### Week 8 (25–31 Jan): Publish
- [ ] README: method, results, failures, how to run
- [ ] 90-second video
- [ ] CV lines with measured numbers
- [ ] NU: draft statement of purpose
- **Gate:** A friend understands the repo in 5 minutes.

### 1–10 Feb: Buffer and NU application

---

## Gate Log

| Week | Gate passed? | What blocked me |
| :--- | :--- | :--- |
| 1 | Yes (7 Dec) | GitHub HTTPS auth (switching to SSH) |
| 2 | Sim 10/10 (Real pending) | Sim clock-init race fixed; real 3x3 arena test remaining |
| 3 | Yes — Sim 8/10 (7 Dec) | AMCL beamskip + robot_radius vs collision_dist fixed; took patrol fallback (3 cylinders) |
| 4 | Yes (7 Dec) | Fixed patrol lane clipping through fixed box in `scenario:=both` |
| 5 | Yes — Sim (7 Dec) | Vel error 0.0144 m/s (<0.05) + 20 unattended trials CSV passed; real bag replay pending |
| 6 | Sim Passed (7 Dec) | Ghost expiry 0.667 s (<1 s) + 10 sim runs (8/10, 1 coll vs 2 reactive); 2 real robot sessions remaining |
| 7 | Sim Done (600/600 v2); Real pending | Full 600-run sim table + plots + 3-page PDF done on `week7-sim-v2-frozen` (`mppi_pred` 91.0% succ / 2.5% coll vs 72.0% / 27.5% reactive MPPI, −90.9% coll); 60 real runs + video next |
| 8 | | |
