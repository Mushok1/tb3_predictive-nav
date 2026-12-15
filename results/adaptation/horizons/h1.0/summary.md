# Randomized Simulation Results

Source manifest: `results/adaptation/horizons/h1.0/episodes.csv`

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | mppi_pred | 3 | 33.3% | 33.3% | 26.8 | 3.52 | 0.179 |
| moving | mppi_pred | 7 | 100.0% | 0.0% | 13.5 | 2.01 | 0.271 |

## Paired comparison

Episodes are paired by episode ID, which gives both controllers identical sampled conditions.

| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |
|---|---:|---:|---:|---:|
