# TurtleBot3 Predictive Dynamic Obstacle Avoidance (ROS 2 Humble)

**Research Question:** Does short-horizon obstacle motion prediction (LiDAR clustering + Kalman filter tracking + expiring predicted costmap layer) reduce collisions on a TurtleBot3 Burger compared with reactive Nav2 MPPI?

## System Overview
- **Platform:** TurtleBot3 Burger (Ubuntu 22.04 + ROS 2 Humble on laptop & Raspberry Pi)
- **Simulation:** Gazebo Classic + seeded dynamic cylinder obstacles
- **Navigation Stack:** Nav2 (`slam_toolbox`, AMCL, DWB / MPPI / MPPI + Prediction)
- **Perception & Prediction Pipeline (Weeks 4–6):**
  1. Transform `/scan` to `odom` and subtract static map walls
  2. Cluster dynamic points via DBSCAN
  3. Associate clusters (nearest-neighbour) and track velocity with a constant-velocity Kalman filter
  4. Project predicted obstacle occupancy up to 2.0 s ahead into an expiring Nav2 costmap layer

## Repository Layout
```text
tb3_predictive_nav/
├── config/          # Nav2, MPPI, and costmap YAML configs
├── docs/            # Notes & NU application drafts
├── launch/          # ROS 2 launch files (sim, robot, experiments)
├── maps/            # Saved static maps (sim & real arena)
├── scripts/         # Setup diagnostics, evaluation, and plotting scripts
├── tb3_predictive_nav/  # Python ROS 2 nodes (moving obstacles, detector, tracker, predictor)
├── worlds/          # Gazebo worlds
└── PROGRESS.md      # 8-week gate tracker & weekly log
```

## Quick Start (Week 1)
```bash
# Build workspace
cd ~/turtlebot3_ws
colcon build --packages-select tb3_predictive_nav
source install/setup.bash

# Check laptop environment
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/check_laptop.sh

# Launch simulation & keyboard teleop
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 run turtlebot3_teleop teleop_keyboard
```

## Results
*To be populated in Week 7 (600 simulated trials across 3 controllers × 4 scenarios + 60 real-robot trials).*
