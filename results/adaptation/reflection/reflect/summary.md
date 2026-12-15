# Randomized Simulation Results

Source manifest: `results/adaptation/reflection/reflect/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi_pred | 3 | 33.3% | 33.3% | 25.7 | 3.73 | 0.177 |
| moving | mppi_pred | 7 | 100.0% | 0.0% | 12.6 | 1.94 | 0.272 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
