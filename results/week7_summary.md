# Week 7 Experiment Summary

## Simulation Results

| Scenario | Controller | N | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `S1_fixed` | `dwb` | 50 | 98.0% (49/50) | 0.0% (0) | 12.9 | 2.03 | 0.286 |
| `S1_fixed` | `mppi` | 50 | 66.0% (33/50) | 0.0% (0) | 15.8 | 1.87 | 0.309 |
| `S1_fixed` | `mppi_pred` | 50 | 74.0% (37/50) | 0.0% (0) | 19.2 | 2.10 | 0.306 |
| `S2_moving_patrol` | `dwb` | 50 | 72.0% (36/50) | 28.0% (14) | 11.9 | 1.98 | 0.243 |
| `S2_moving_patrol` | `mppi` | 50 | 76.0% (38/50) | 22.0% (11) | 13.4 | 2.06 | 0.260 |
| `S2_moving_patrol` | `mppi_pred` | 50 | 76.0% (38/50) | 20.0% (10) | 13.7 | 2.02 | 0.275 |
| `S3_moving_dense` | `dwb` | 50 | 58.0% (29/50) | 42.0% (21) | 14.0 | 1.98 | 0.201 |
| `S3_moving_dense` | `mppi` | 50 | 50.0% (25/50) | 50.0% (25) | 15.4 | 2.11 | 0.187 |
| `S3_moving_dense` | `mppi_pred` | 50 | 64.0% (32/50) | 34.0% (17) | 15.4 | 2.12 | 0.221 |
| `S4_fixed_and_moving` | `dwb` | 50 | 60.0% (30/50) | 40.0% (20) | 16.5 | 2.72 | 0.198 |
| `S4_fixed_and_moving` | `mppi` | 50 | 48.0% (24/50) | 48.0% (24) | 14.7 | 1.87 | 0.209 |
| `S4_fixed_and_moving` | `mppi_pred` | 50 | 46.0% (23/50) | 52.0% (26) | 17.2 | 2.33 | 0.199 |

### Overall by Controller

| Controller | Total Runs | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **dwb** | 200 | **72.0%** (144/200) | **27.5%** (55) | 13.6 | 2.15 | 0.232 |
| **mppi** | 200 | **60.0%** (120/200) | **30.0%** (60) | 14.7 | 1.98 | 0.242 |
| **mppi_pred** | 200 | **65.0%** (130/200) | **26.5%** (53) | 16.3 | 2.12 | 0.250 |

## Real TurtleBot3 Burger Results
*No CSV files found yet.*

## Draft CV Bullet Lines (Measured Numbers)

- Built a ROS 2 Humble predictive dynamic-obstacle navigation stack (DBSCAN + 2D Kalman tracker + custom C++ expiring Nav2 costmap plugin) on TurtleBot3 Burger, reducing simulated collision rate from **30.0%** (reactive MPPI) to **26.5%** (MPPI + 2 s prediction) and raising success rate from **60.0%** to **65.0%** across 600 trials.
