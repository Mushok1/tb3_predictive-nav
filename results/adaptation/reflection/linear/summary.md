# Randomized Simulation Results

Source manifest: `results/adaptation/reflection/linear/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi_pred | 3 | 66.7% | 0.0% | 39.0 | 4.79 | 0.158 |
| moving | mppi_pred | 7 | 100.0% | 0.0% | 14.3 | 2.16 | 0.255 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
