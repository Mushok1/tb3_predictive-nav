# Randomized Simulation Results

Source manifest: `results/adaptation/tune/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi | 15 | 46.7% | 53.3% | 16.7 | 2.32 | 0.183 |
| both | mppi_pred | 15 | 80.0% | 6.7% | 26.2 | 3.46 | 0.210 |
| moving | mppi | 15 | 80.0% | 20.0% | 10.1 | 1.65 | 0.246 |
| moving | mppi_pred | 15 | 100.0% | 0.0% | 13.7 | 2.03 | 0.277 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
| both | 15 | 8 (53.3%) | 1 (6.7%) | -46.7% |
| moving | 15 | 3 (20.0%) | 0 (0.0%) | -20.0% |
