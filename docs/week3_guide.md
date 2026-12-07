# Week 3 Runbook — MPPI & Moving Obstacles

**Week 3 Gate:** MPPI reaches **8 of 10 simulated goals** among moving cylinders, counting **any collision as a failure**.  
**Fallback:** `mode:=patrol num_obstacles:=3` (straight back-and-forth lines, at most 3 obstacles).

---

## 1. Run MPPI + Moving Cylinders in Simulation (Gate Test)

### Terminal 1 — Launch arena + MPPI + 4 seeded moving cylinders (0.05–0.20 m/s)
```bash
ros2 launch tb3_predictive_nav week3_sim.launch.py num_obstacles:=4 seed:=42 mode:=bounce
```

### Terminal 2 — Run the 10-goal evaluator (once Nav2 + red cylinders are active)
```bash
ros2 run tb3_predictive_nav goal_evaluator --ros-args -p use_sim_time:=true
```

*(Optional RViz tip: Add `MarkerArray` → `/sim_obstacles/markers` to see ground-truth 2 s velocity arrows.)*

### Fallback (if `bounce` with 4 cylinders drops below 8/10 after tuning)
```bash
ros2 launch tb3_predictive_nav week3_sim.launch.py num_obstacles:=3 seed:=42 mode:=patrol
```

---

## 2. Run MPPI on the Real TurtleBot3 Burger
Keep `ros2 launch turtlebot3_bringup robot.launch.py` running on the Pi, then on the laptop:
```bash
ros2 launch tb3_predictive_nav nav2.launch.py \
  use_sim_time:=false \
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml \
  params_file:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/nav2_mppi_real.yaml
```
Set `2D Pose Estimate` in RViz and test a few goals in your real arena.

---

## 3. Record Real Moving-Box LiDAR Data (for Week 4 & 5 at Home)
With the real Burger running bringup (stationary first, then optionally driving slowly):
```bash
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/record_real_lidar.sh moving_box
```
Pull a cardboard box (> 25 cm tall) smoothly by string across the LiDAR field of view at ~0.10–0.20 m/s for 3–5 passes, then press `Ctrl+C`.
*(Replay at home with `ros2 bag play bags/<bag_folder> --loop`.)*
