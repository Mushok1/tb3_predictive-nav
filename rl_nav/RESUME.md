# test3 Option 4 (BC + DAgger -> PPO) — Saved Progress & Resume Guide

## Saved Checkpoints (`rl_nav/models/`)
- `bc_policy.pt` / `bc_policy.npz` — Stage 1 (`BC + 2× DAgger`, 171,284 transitions): **73.3% overall** (`96.7%` on `S3_moving_dense`, `73.3%` on `S5_changing`).
- `ppo_policy.pt` / `ppo_policy.npz` — Stage 2 (`PPO`, Update 20 best checkpoint): **79.0% overall** (`S4+S5` lifted **62.5% → 72.5%**).

## 1. Resume Stage 2 PPO Training Later
Skips Stage 1 and resumes PPO directly from `ppo_policy.pt` (saves final chart & Markdown table to `results/test3_bc_vs_ppo.{png,md}`):
```bash
PYTHONPATH=/home/ayan/test3:/home/ayan/test3/.pydeps \
python3 /home/ayan/test3/rl_nav/train_bc_ppo.py \
  --resume /home/ayan/test3/rl_nav/models/ppo_policy.pt \
  --ppo-updates 45
```

## 2. Test Current `ppo_policy.npz` Live in Gazebo (Isolated `test3/install`)
**Terminal 1 — Launch Gazebo + RViz + RL Local Planner:**
```bash
source /opt/ros/humble/setup.bash && source /home/ayan/test3/install/setup.bash
ros2 launch tb3_predictive_nav test3_rl_sim.launch.py scenario:=both seed:=404 use_vo_shield:=true
```
*(Set `use_vo_shield:=false` to test pure end-to-end PPO without the Space-Time VO safety shield.)*

**Terminal 2 — Run 10-goal evaluator:**
```bash
source /opt/ros/humble/setup.bash && source /home/ayan/test3/install/setup.bash
ros2 run tb3_predictive_nav goal_evaluator --ros-args -p use_sim_time:=true
```
