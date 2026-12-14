# test3 Option 4 (BC + DAgger -> PPO) — Saved Progress & Resume Guide

**Branch:** `test3` (isolated copy at `/home/ayan/test3`, built in `/home/ayan/test3/install`, zero conflict with `~/turtlebot3_ws`).

## Completed Milestones
1. **Stage 1 (`BC + 2× DAgger`, 171,284 transitions):** `rl_nav/models/bc_policy.{pt,npz}` — `73.3%` overall in 2D (`96.7%` on `S3_moving_dense`, `73.3%` on `S5_changing`).
2. **Stage 2 (`PPO` Fine-Tuning, 65 total updates):** `rl_nav/models/ppo_policy.{pt,npz}` — **`78.7%` overall** on 150 held-out 2D episodes (`S1` 76.7%, `S2` 96.7% / 3.3% coll). Plot & table: `results/test3_bc_vs_ppo.{png,md}`.
3. **Zero-Shot Gazebo Validation (50 trials, `results/test3_gazebo_summary.md`):**
   - `PPO + 20 Hz VO Shield`: **90.0% (36/40) overall, 2.5% (1/40) collisions** (`S1` 90%, `S2` 100%, `S3` 100%, `S4` 70% / 1 coll) — running pure NumPy (`0.5 ms/tick`, no Nav2 MPPI).
   - `Pure PPO` (`S2`): **90.0% (9/10), 10.9 s** mean time.
4. **Real TurtleBot3 Burger Hardware Stack Ready (Map-Free + E-Stop):**
   - **Latched Keyboard E-Stop:** `tb3_predictive_nav/keyboard_estop.py` (`SPACE` = instant stop & hold `/estop=True`, `r` = resume), wired into both `rl_local_planner.py` and `predictive_safety_filter.py`.
   - **Map-Free Live SLAM Navigation:** `launch/test3_rl_mapless_real.launch.py` + `config/slam_fast_real.yaml` (`1.0 s` / `0.15 m` updates) + `config/tb3_test3_rl.rviz` (crash-free native `2D Goal Pose`).
   - **Real-Hardware Fixes Applied:** strict `goal_seq` single-goal preemption, atomic live-SLAM map snapshots, live `/scan` burned into 5 cm BFS grid every `0.5 s`, stationary wall track filtering (`speed >= 0.07 m/s`), pure in-place turn passthrough in VO shield, PPO detour alignment, and 4 s geodesic box bypass.

---

## Resume Real Hardware Testing (Map-Free, 3 Terminals)

**1. Pi SSH Terminal — Bringup only (leave open; charge battery if < 11.1 V):**
```bash
ssh ubuntu@172.16.228.218
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02
ros2 launch turtlebot3_bringup robot.launch.py
```

**2. Laptop Terminal 1 — Keyboard E-Stop FIRST (`SPACE` = stop, `r` = resume):**
```bash
source ~/test3/install/setup.bash
ros2 run tb3_predictive_nav keyboard_estop
```

**3. Laptop Terminal 2 — Map-Free PPO + Live SLAM + 20 Hz VO Shield + RViz:**
```bash
source ~/test3/install/setup.bash
ros2 launch tb3_predictive_nav test3_rl_mapless_real.launch.py
```
Click **`2D Goal Pose`** on the RViz top toolbar to send goals (and change goals anytime mid-drive).

---

## Optional: Continue PPO Training Further or Run Gazebo Demo
- **Resume PPO training:**
```bash
PYTHONPATH=/home/ayan/test3:/home/ayan/test3/.pydeps python3 /home/ayan/test3/rl_nav/train_bc_ppo.py --resume /home/ayan/test3/rl_nav/models/ppo_policy.pt --ppo-updates 45
```
- **Watch `PPO + VO` live in Gazebo:**
```bash
source ~/test3/install/setup.bash
ros2 launch tb3_predictive_nav test3_rl_sim.launch.py scenario:=moving num_obstacles:=5 mode:=bounce
```
