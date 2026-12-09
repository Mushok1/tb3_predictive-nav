# Week 7 Experiment Summary

## Simulation Results

| Scenario | Controller | N | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `S1_fixed` | `dwb` | 50 | 98.0% (49/50) | 0.0% (0) | 12.9 | 2.03 | 0.286 |
| `S1_fixed` | `mppi` | 50 | 100.0% (50/50) | 0.0% (0) | 12.1 | 2.05 | 0.272 |
| `S1_fixed` | `mppi_pred` | 50 | 100.0% (50/50) | 0.0% (0) | 12.2 | 2.04 | 0.272 |
| `S2_moving_patrol` | `dwb` | 50 | 72.0% (36/50) | 28.0% (14) | 11.9 | 1.98 | 0.243 |
| `S2_moving_patrol` | `mppi` | 50 | 74.0% (37/50) | 26.0% (13) | 10.6 | 1.95 | 0.258 |
| `S2_moving_patrol` | `mppi_pred` | 50 | 98.0% (49/50) | 0.0% (0) | 14.0 | 2.14 | 0.312 |
| `S3_moving_dense` | `dwb` | 50 | 58.0% (29/50) | 42.0% (21) | 14.0 | 1.98 | 0.201 |
| `S3_moving_dense` | `mppi` | 50 | 58.0% (29/50) | 40.0% (20) | 12.0 | 2.03 | 0.203 |
| `S3_moving_dense` | `mppi_pred` | 50 | 90.0% (45/50) | 6.0% (3) | 20.6 | 2.79 | 0.231 |
| `S4_fixed_and_moving` | `dwb` | 50 | 60.0% (30/50) | 40.0% (20) | 16.5 | 2.72 | 0.198 |
| `S4_fixed_and_moving` | `mppi` | 50 | 56.0% (28/50) | 44.0% (22) | 13.8 | 2.23 | 0.187 |
| `S4_fixed_and_moving` | `mppi_pred` | 50 | 76.0% (38/50) | 4.0% (2) | 20.3 | 2.99 | 0.206 |

### Overall by Controller

| Controller | Total Runs | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **dwb** | 200 | **72.0%** (144/200) | **27.5%** (55) | 13.6 | 2.15 | 0.232 |
| **mppi** | 200 | **72.0%** (144/200) | **27.5%** (55) | 12.0 | 2.05 | 0.230 |
| **mppi_pred** | 200 | **91.0%** (182/200) | **2.5%** (5) | 16.4 | 2.45 | 0.255 |

## Real TurtleBot3 Burger Results
*No CSV files found yet.*

## Draft CV Bullet Lines (Measured Numbers)

- Built a ROS 2 Humble predictive dynamic-obstacle navigation stack (DBSCAN + 2D Kalman tracker + custom C++ expiring Nav2 costmap plugin) on TurtleBot3 Burger, reducing simulated collision rate from **27.5%** (reactive MPPI) to **2.5%** (MPPI + 2 s prediction) and raising success rate from **72.0%** to **91.0%** across 600 trials.
