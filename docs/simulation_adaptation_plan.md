# Simulation Adaptation Plan

This plan extends the existing MPPI vs. MPPI + prediction evaluation without overwriting the Week 7 frozen results. Work on the `test1` checkout.

## Goal

Find controller and prediction settings that remain safe as moving-obstacle conditions change. Optimize collision avoidance first, then goal success, minimum clearance, and completion time. This is parameter tuning and robustness evaluation; it is not neural-network training.

## Phase 1: Preserve and reproduce the baseline

The existing `scripts/run_week7_sim_suite.py` writes the frozen comparison to `results/week7_sim/`. Do not use `--force` there. Create a new output directory for all adaptation runs, for example:

```bash
python3 scripts/run_week7_sim_suite.py \
  --runs-per-case 10 \
  --controllers mppi mppi_pred \
  --out-dir results/adaptation/baseline
```

The existing suite currently uses four fixed scenario definitions and one seed per scenario. This baseline command reproduces those conditions; it does not yet randomize conditions per trial.

## Phase 2: Small, controlled parameter sweep

Compare a limited set of candidates, changing one family of settings at a time:

- MPPI: prediction horizon, sampling count, temperature, and obstacle/goal critic weights.
- Prediction: obstacle prediction horizon and predicted-costmap expiry/inflation settings.
- Keep the current baseline YAML unchanged. Store every candidate in its own YAML file and record its parameter values in the run metadata.
- Use a small smoke batch first, then at least 30 trials per scenario for promising candidates.

Select candidates by lowest collision rate. Break ties by higher success, then greater minimum clearance, then shorter successful-run time. Keep the evaluation seeds fixed while comparing candidates so each sees the same conditions.

## Phase 3: Randomized training/tuning set

Use the new `scripts/run_randomized_sim.py` runner. It launches a fresh Gazebo/Nav2 process per episode, writes a resumable `episodes.csv` manifest, and saves each raw evaluator CSV and simulator log under the selected adaptation output directory. Both controllers share the same sampled episode manifest, making their conditions comparable. Example smoke run:

```bash
python3 scripts/run_randomized_sim.py --episodes 2 --controllers mppi mppi_pred \
  --scenarios moving both --split tune
```

Run a larger tuning batch with `--episodes 30`. For a separate held-out set, use `--split heldout` and a new output directory. Do not use held-out results to select parameters. Sampling is reproducible from `--seed`; an existing manifest is resumed by episode ID. Remove or choose a new output directory to regenerate a manifest.

Each sampled episode varies conditions within these initial ranges:

- Moving obstacle count: 1–5.
- Obstacle speed: 0.05–0.20 m/s initially; expand only after stable results.
- Motion: patrol and bounce modes.
- Scenario: moving-only and fixed-plus-moving.
- Vary obstacle seed and select one of the existing safe arena goals per episode. The robot start remains the evaluator's configured start pose.

The randomized runner changes obstacle count, speed range, motion mode, obstacle seed, scenario, and goal for each episode. The existing fixed-cell suite remains a non-randomized benchmark.

## Phase 4: Held-out evaluation

Reserve a seed list that is never used for tuning. Run baseline and selected candidate on identical held-out seeds, with the same start/goal and sampled obstacle settings. Report per-scenario and aggregate:

- Success and collision rates.
- Minimum clearance.
- Completion time and path length for successful trials.
- Sample count and confidence intervals, especially for collision rate.

Do not select final settings using held-out outcomes; if settings change after seeing those results, create a new held-out seed set.

## Phase 5: Decide whether policy learning is warranted

If tuned MPPI + prediction performs consistently on held-out random scenarios, keep that simpler controller. If it fails on identifiable condition groups, first check perception/tracking and parameter limits. Only then consider imitation learning or reinforcement learning as a separate controller, evaluated against the same held-out episode manifest and safety metrics.

## Run bookkeeping

Keep all new CSVs and logs below `results/adaptation/`. Record the git commit, ROS/Gazebo versions, parameter YAML, scenario, random seed, obstacle count and speed range for each batch. Never mix these files into `results/week7_sim/` or regenerate the frozen Week 7 summary from adaptation CSVs.

## Completed adaptation pass (15 Dec 2026)

The randomized runner was executed with an isolated ROS domain (`87`) to avoid discovery collisions with another active workspace. It ran 30 matched tuning episodes (15 `moving`, 15 `both`) at the existing 2.0 s prediction horizon. Then 10 matched tuning episodes were repeated with `mppi_pred` horizons 1.0, 1.5, and 2.5 s. A separate 20-episode held-out set compared `mppi` with `mppi_pred` at 1.5 s. The start pose was excluded from sampled goals after an initial run exposed a zero-distance goal in the source list.

Tuning-set baseline (`mppi_pred`, 2.0 s) vs reactive MPPI:

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) |
|---|---|---:|---:|---:|---:|
| moving | mppi | 15 | 80.0% | 20.0% | 10.1 |
| moving | mppi_pred | 15 | 100.0% | 0.0% | 13.7 |
| both | mppi | 15 | 46.7% | 53.3% | 16.7 |
| both | mppi_pred | 15 | 80.0% | 6.7% | 26.2 |

The 10-episode horizon sweep had three `both` and seven `moving` episodes. Horizons 1.0 and 1.5 s each had one collision and one timeout (both in `both`); 2.5 s had the same collision/timeout outcomes and longer successful times. The 1.5 s setting had a small mean-clearance advantage over 1.0 s on the moving subset, so it was selected for held-out evaluation. This is a small exploratory sweep, not strong evidence that 1.5 s is universally optimal.

Held-out results at 1.5 s:

| Scenario | Controller | N | Success | Collisions | Mean successful time (s) |
|---|---|---:|---:|---:|---:|
| moving | mppi | 9 | 22.2% | 77.8% | 6.2 |
| moving | mppi_pred | 9 | 88.9% | 11.1% | 20.9 |
| both | mppi | 11 | 54.5% | 45.5% | 10.3 |
| both | mppi_pred | 11 | 81.8% | 0.0% | 18.8 |

These results support continuing with predictive navigation: across the held-out 20 matched episodes, `mppi_pred` had 1 collision versus 12 for `mppi`, with higher success but longer successful travel times. It does not constitute neural-network training; the robot controller was evaluated and one prediction parameter was tuned. The artifacts and full per-episode records are in `results/adaptation/`.
