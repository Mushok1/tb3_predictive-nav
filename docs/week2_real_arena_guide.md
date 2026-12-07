# Week 2 Runbook — Fixed Obstacles (Sim → Real 3 × 3 m Arena)

**Week 2 Gate:** Real TurtleBot3 Burger reaches **8 of 10 goals with zero collisions**.  
**Fallback:** Smaller arena + `config/nav2_dwb_slow.yaml` (`0.15 m/s`).

---

## Part A — Simulation First (Laptop)

### A1. Practice SLAM mapping in the 3 × 3 m arena
```bash
# Terminal 1: 3x3 m arena in Gazebo
ros2 launch tb3_predictive_nav sim_arena.launch.py

# Terminal 2: slam_toolbox + RViz
ros2 launch tb3_predictive_nav slam.launch.py use_sim_time:=true

# Terminal 3: drive slowly around every box
ros2 run turtlebot3_teleop teleop_keyboard

# Terminal 4 (when map looks clean): save it
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/save_map.sh sim_slam
```

### A2. Run Nav2 + 10-goal benchmark in simulation
```bash
# Terminal 1: 3x3 m arena in Gazebo
ros2 launch tb3_predictive_nav sim_arena.launch.py

# Terminal 2: Nav2 (uses exact arena_3x3.yaml, or pass map:=.../maps/sim_slam.yaml)
ros2 launch tb3_predictive_nav nav2.launch.py use_sim_time:=true

# Terminal 3: run all 10 goals automatically & save CSV
ros2 run tb3_predictive_nav goal_evaluator --ros-args -p use_sim_time:=true
```
Target: **10/10** in sim before touching the real robot.

---

## Part B — Real 3 × 3 m Arena (Pi = Bringup Only, Laptop = SLAM/Nav2)

### B1. Build the physical arena
- Boundary ~**3 × 3 m** (walls, tape + cardboard boxes/boards).
- Every obstacle box **taller than 25 cm** (Burger LiDAR sits at ~17 cm).
- Leave corridors **≥ 0.70 m** wide between boxes and walls (Burger diameter is ~21 cm).
- Mark the robot's home/start spot on the floor with tape so every session starts at the same pose.

### B2. Map the real arena
```bash
# On the Raspberry Pi (SSH): bringup ONLY
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py

# On the Laptop — Terminal 1: SLAM
ros2 launch tb3_predictive_nav slam.launch.py use_sim_time:=false

# On the Laptop — Terminal 2: keyboard teleop (drive slowly, smooth turns!)
ros2 run turtlebot3_teleop teleop_keyboard

# On the Laptop — Terminal 3: save real map
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/save_map.sh real_arena
```

### B3. Navigate on the real robot (10-goal Gate Test)
Keep `turtlebot3_bringup robot.launch.py` running on the Pi.

```bash
# On the Laptop — Terminal 1: Nav2 on laptop
ros2 launch tb3_predictive_nav nav2.launch.py \
  use_sim_time:=false \
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml
```
1. In RViz, click **2D Pose Estimate** to align the Burger on `real_arena.yaml` (verify laser scan overlaps the walls cleanly!).
2. Test 1–2 manual **Nav2 Goal** clicks in RViz first.
3. For the **10-goal gate test**, either:
   - Copy `config/week2_sim_goals.yaml` to `config/week2_real_goals.yaml` with 10 safe `(x, y)` coordinates read from RViz (`Publish Point`), then run with safety pause:
     ```bash
     ros2 run tb3_predictive_nav goal_evaluator \
       --goals ~/turtlebot3_ws/src/tb3_predictive_nav/config/week2_real_goals.yaml \
       --interactive
     ```
   - Keep a hand ready to stop the robot (Ctrl+C or teleop/power switch).

### B4. If the real robot clips corners or oscillates (Fallback)
Switch to `0.15 m/s` max speed:
```bash
ros2 launch tb3_predictive_nav nav2.launch.py \
  use_sim_time:=false \
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml \
  params_file:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/nav2_dwb_slow.yaml
```
