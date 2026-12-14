# test3 Option 4 Benchmark: Behavior Cloning (BC) -> PPO RL Fine-Tuning

| Scenario | Space-Time VO Expert | BC (Stage 1) | **PPO Fine-Tuned (Stage 2)** |
| :--- | :---: | :---: | :---: |
| `S1_fixed` | 60.0% (0.0% coll, 9.8s) | 60.0% (3.3% coll, 8.6s) | **76.7% (3.3% coll, 10.4s)** |
| `S2_moving_patrol` | 93.3% (0.0% coll, 18.0s) | 80.0% (13.3% coll, 13.6s) | **96.7% (3.3% coll, 15.1s)** |
| `S3_moving_dense` | 96.7% (3.3% coll, 12.2s) | 96.7% (3.3% coll, 9.4s) | **86.7% (13.3% coll, 11.3s)** |
| `S4_fixed_and_moving` | 73.3% (0.0% coll, 17.8s) | 56.7% (36.7% coll, 13.4s) | **63.3% (36.7% coll, 16.5s)** |
| `S5_changing` | 83.3% (0.0% coll, 13.3s) | 73.3% (23.3% coll, 17.5s) | **70.0% (30.0% coll, 11.8s)** |
| `OVERALL` | 81.3% (0.7% coll, 14.4s) | 73.3% (16.0% coll, 12.4s) | **78.7% (17.3% coll, 13.0s)** |
