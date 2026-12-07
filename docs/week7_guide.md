# Week 7 Runbook — All Experiments (600 Sim Runs + 60 Real Runs)

**Week 7 Gate:** Complete simulation table (`600` runs), `60` logged real runs, usable video.  
**Fallback:** `20` simulated runs per case (`240` total) and `5` real runs per case (`30` total).

---

## 0. Freeze One Code Version Before Starting (Week 6 Rule)
Once you finish your 2 real-robot tuning sessions and commit any final parameter tweaks:
```bash
cd ~/turtlebot3_ws/src/tb3_predictive_nav
git tag -a week7-frozen -m "Frozen code version for all Week 7 experiments"
git push origin week7-frozen
```

---

## 1. Nights — Automated Headless Simulation Suite (600 Runs)
Runs **3 controllers** (`dwb`, `mppi`, `mppi_pred`) × **4 scenarios** (`S1_fixed`, `S2_moving_patrol`, `S3_moving_dense`, `S4_fixed_and_moving`) × **50 runs** = **600 runs**.

Safe to `Ctrl+C` between nights — completed `(controller, scenario)` CSVs are automatically skipped on resume!

```bash
# Quick 1-scenario smoke test (~5 min) before launching overnight:
python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_sim_suite.py \
  --runs-per-case 5 --controllers mppi mppi_pred --scenarios S2_moving_patrol

# Full 600-run overnight suite (allow 2-3 nights):
python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_sim_suite.py --runs-per-case 50

# Official Week 7 fallback (240 runs):
python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_sim_suite.py --runs-per-case 20
```

---

## 2. Days — Real Robot Experiments (60 Runs)
- **Protocol:** `mppi` vs `mppi_pred` × 3 scenarios (`fixed`, `moving`, `both`) × `10` runs each = `60` runs (fallback: `5` runs each = `30`).
- **Moving obstacle:** cardboard box (> 25 cm tall) pulled smoothly by string along tape-marked floor lines for repeatable paths & speeds.
- **Safety:** Always have someone beside the Burger ready to stop it. **Film everything** (needed for the Week 8 90-second video!).

```bash
# On the Pi:
ros2 launch turtlebot3_bringup robot.launch.py

# On the Laptop (reactive MPPI):
ros2 launch tb3_predictive_nav nav2.launch.py use_sim_time:=false \
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml \
  params_file:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/nav2_mppi_real.yaml

# OR on the Laptop (MPPI + 2s Prediction):
ros2 launch tb3_predictive_nav real_predictive_nav.launch.py \
  map:=$HOME/turtlebot3_ws/src/tb3_predictive_nav/maps/real_arena.yaml

# Log each batch interactively (Press Enter before each run):
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi fixed 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi moving 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi both 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi_pred fixed 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi_pred moving 10
bash ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/run_week7_real.sh mppi_pred both 10
```

---

## 3. Generate Final Results Tables, Plots, and CV Lines
```bash
python3 ~/turtlebot3_ws/src/tb3_predictive_nav/scripts/analyze_results.py
```
Outputs `results/week7_summary.md` and `results/fig_sim_success_collision.png`.
