# Randomized Simulation Results

Source manifest: `results/adaptation/heldout_h1.5/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi | 11 | 54.5% | 45.5% | 10.3 | 1.80 | 0.208 |
| both | mppi_pred | 11 | 81.8% | 0.0% | 18.8 | 2.81 | 0.236 |
| moving | mppi | 9 | 22.2% | 77.8% | 6.2 | 1.11 | 0.166 |
| moving | mppi_pred | 9 | 88.9% | 11.1% | 20.9 | 3.07 | 0.213 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
| both | 11 | 5 (45.5%) | 0 (0.0%) | -45.5% |
| moving | 9 | 7 (77.8%) | 1 (11.1%) | -66.7% |
