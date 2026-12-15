# Randomized Simulation Results

Source manifest: `results/adaptation/horizons/h1.5/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi_pred | 3 | 33.3% | 33.3% | 26.4 | 3.82 | 0.182 |
| moving | mppi_pred | 7 | 100.0% | 0.0% | 13.5 | 1.99 | 0.282 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
