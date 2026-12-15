# Randomized Simulation Results

Source manifest: `results/adaptation/horizons/h2.5/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi_pred | 3 | 33.3% | 33.3% | 53.2 | 5.54 | 0.168 |
| moving | mppi_pred | 7 | 100.0% | 0.0% | 13.8 | 2.02 | 0.273 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
