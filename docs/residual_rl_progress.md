# Residual RL (option 5) — progress and how to continue

Branch `test2`, workspace `~/turtlebot3_ws_test2` (separate from `main` in `~/turtlebot3_ws`).

## Idea
Nav2 MPPI + prediction stays unchanged. A SAC policy adds a small correction
(dv ≤ 0.06 m/s, dw ≤ 0.6 rad/s) to MPPI's command; the predictive safety filter stays last.

```
Nav2 MPPI (+prediction layer) -> velocity_smoother -> /cmd_vel_raw
   -> residual_policy (off | train | policy) -> /cmd_vel_residual
   -> predictive_safety_filter -> /cmd_vel
```

## Done
| Stage | What | Status |
|---|---|---|
| 1 | `tb3_predictive_nav/residual_policy.py`, wired into `launch/week6_pred.launch.py` (`residual_mode`, `residual_model`) | verified in sim: 46-D obs at ~9.5 Hz, zero action = exact pass-through, (+1,−1) → +0.060 / −0.600 |
| 2 | `tb3_predictive_nav/residual_env.py` (Gymnasium, Nav2 in loop) + `/sim_obstacles/randomize` in `moving_obstacles.py` (`pool_size`) | verified: random start/goal/obstacles per episode, outcomes detected |
| 3 | `scripts/train_residual.py` (SAC, owns an isolated sim: ROS_DOMAIN_ID 88, own Gazebo port, readiness wait, relaunch on crash, checkpoints, `episodes.csv`, TensorBoard) | smoke-tested; two fixes applied (below) |
| 4 | `scripts/eval_residual.py` (paired eval: zero residual vs policy on identical unseen seeds) | written, not run yet |

Fixes found in smoke tests:
1. Gazebo port clash between runs → each training/eval sim gets its own `GAZEBO_MASTER_URI`.
2. SAC gradient steps (~30 ms) stalled the 10 Hz loop → learn between episodes
   (`train_freq=(1,'episode')`, `gradient_steps=-1`, `torch.set_num_threads(2)`): 8.3–9.1 steps/s.
3. SB3 resets (sends the next goal) *before* learning → Nav2 drove ~20 s with no residual.
   Fix: Gazebo is paused (`/pause_physics`) during learning, unpaused after.
   Verified (smoke test #3, 3 000 steps): every episode 6.7–9.8 steps/s, no stalled episodes.

Also ready (code only, waiting for a trained model):
- `scripts/run_week7_sim_suite.py --controllers mppi_pred_rl --rl-model <final.zip>` (opt-in 4th controller).
- `launch/real_predictive_nav.launch.py residual_mode:=policy residual_model:=<final.zip>`
  (real limits 0.18 / −0.16 / 1.6; default `none` = unchanged). Robot test only with the user present.

## Status 14 Dec 2026: first full run (`sac_v1`) FAILED - fix before retraining
Kept as `results/rl/sac_v1_failed/` (train.log, episodes.csv, sim.log) for debugging; do not use its model.
- Healthy only for the first ~1 335 steps (7 episodes: 4 success, 2 collision, 1 timeout).
- From episode 8 (step ~1 360, i.e. right after the FIRST learning phase = first Gazebo
  pause/unpause) every episode was a "timeout" with only 27 steps -> obs / sim clock stalled.
  Smoke tests passed this point, but this time another Gazebo (`~/test3`) ran concurrently.
- Then rclpy `ActionClient` TypeError -> trainer's recovery relaunch failed in a loop with
  `Context.init() must only be called once` (ResidualNavEnv calls rclpy.init() again), spawning
  extra gzservers. All stopped and cleaned up.

Fix list before the next full run:
1. `residual_env.py`: init ROS once (guard / `rclpy.try_shutdown()` + re-init on relaunch);
   recreate the node + action client cleanly after a relaunch.
2. After `unpause()` verify the sim clock advances and /rl/obs flows (wait_until_ready-style check);
   if not, raise so the trainer relaunches. Log pause/unpause failures.
3. Trainer watchdog: if N consecutive episodes have < 50 steps, stop and relaunch the sim.
4. Re-run a smoke test that goes through several learning phases (e.g. 6 000 steps) and do not
   run other Gazebo instances (`~/test3`) during training.

## Status (later, 14 Dec 2026): root cause found and fixed
- Root cause of the `sac_v1` failure: `run_week7_sim_suite.py` `cleanup_stray_gazebo()` ran
  `pkill -9 -x gzserver`, killing EVERY Gazebo on the machine (the `~/test3` suite was running),
  including the training sim, after 7 episodes. The env used wall time, so the dead sim looked
  like 27-step "timeouts"; recovery then failed on a second `rclpy.init()`.
- Fixes: env node on sim time; 3 missing /rl/obs in a row = dead sim -> raise; unpause must
  resume the clock; ROS initialised once; watchdog for 5 degenerate episodes; one episode logger
  across relaunches; suite cleanup only kills Gazebo on its own GAZEBO_MASTER_URI port.
- Verified with a 6 000-step run + fault injection: suite cleanup no longer touches training;
  killing the training Gazebo -> detected, checkpoint saved, sim relaunched, training continued.
  20 episodes, 0 degenerate, 9.8-9.9 steps/s.
- NOTE: the suite copies in `~/turtlebot3_ws` (main) and `~/test3` still have the old blanket
  `pkill -9 gzserver`. Running them during training kills the training sim; the trainer now
  recovers automatically, but avoid it or port this fix there.

## Status 15 Dec 2026: `sac_v2` stopped at 45 013 steps (did not recover) -> `sac_v3` running
`sac_v2` (kept in `results/rl/sac_v2/`, do not use its model), success / collision per 25 episodes:

| episodes | steps | action scale | success | collision | timeout |
|---|---|---|---|---|---|
| 1-25 | 0.3k-5.4k | 0.25-0.45 | 92% | 4% | 4% |
| 26-50 | 5.5k-13.5k | 0.45-0.76 | 24% | 40% | 36% |
| 51-75 | 14k-21k | 1.0 | 64% | 8% | 28% |
| 76-100 | 22k-32k | 1.0 | 20% | 28% | 52% |
| 101-142 | 32k-45k | 1.0 | 20-24% | ~50% | ~30% |

Diagnosis: the policy learned to push speed (10 reward per metre of progress) while a collision cost
only 15 (= 1.5 m of progress), so risky driving paid off. Changes for `sac_v3` (from scratch):
- residual caps 0.06 / 0.6 -> **0.04 m/s / 0.4 rad/s** (`residual_policy.py` defaults; also used on
  the real robot and in the suite)
- reward: collision -15 -> **-50**, success +10 -> **+20**, proximity penalty 0.3 -> **1.0**
  below **0.30 m** (was 0.25), action penalty 0.02 -> **0.1** (`residual_env.py` defaults)
- SAC `target_entropy` -2 -> **-4** (less exploration)

`sac_v3` result: same decline (success ~70% early -> ~25%, collisions -> ~48% by 40k steps).
Stopped at 40 706 steps. Paired deterministic eval (20 unseen seeds): plain MPPI 45% success /
20% collision vs policy 30% / 30% -> the policy hurts, BUT the baseline itself was far below the
benchmark (91%): the training environment was the main problem.

## Status 15 Dec 2026 (later): environment fixed, `sac_v4` started
Environment bugs found with `eval_residual.py --baseline-only` (zero residual, 40 episodes) and
per-second replays of failing seeds:
1. Patrol cylinders were placed without checking the robot start, and moved during the few seconds
   of robot reset/relocalisation -> collisions 0.1-2 s into episodes. Fix: park all cylinders during
   the reset, lay out the new ones afterwards (>= 0.70 m from the start, also in patrol mode).
2. Starts/goals 0.30 m from walls -> 0.40 m (robot radius 0.135 + inflation 0.24).
3. Obstacle speeds up to 0.30 m/s (faster than the robot, 0.22) -> capped at 0.22.
4. Main cause of timeouts: goal heading = straight start->goal direction while the planned path
   reaches the goal from the side; within 0.4 m MPPI's GoalAngleCritic cancelled GoalCritic and the
   robot froze ~0.25 m from the goal (> 0.18 tolerance) until timeout. Fix: goal heading = direction
   of the last 0.3 m of the planned path (`ComputePathToPose`).

Plain MPPI + prediction on the training distribution (40 episodes, seeds 200000+):

| environment | success | collision | timeout |
|---|---|---|---|
| original | 60% | 10% | 30% |
| fixes 1-3 | 60% | 5% | 35% |
| fixes 1-4 (current) | **75%** | **7.5%** | **17.5%** |

Comparable to the benchmark's hardest scenario (S4: mppi_pred 76%). Remaining timeouts are patrol
cylinders blocking the corridor the robot needs - the case the residual should learn to handle.
`sac_v4`: same settings as `sac_v3` (caps 0.04/0.4, reward v3, target_entropy -4), new environment.
Target: beat 75% / 7.5% in the paired eval.

**Result (stopped at 40 533 steps, checkpoint kept):** same collapse as v2/v3 even on the fixed env:

| episodes | steps | action scale | success | collision | timeout |
|---|---|---|---|---|---|
| 1-25 | 0.1k-6.7k | 0.25-0.50 | 76% | 8% | 16% |
| 26-50 | 7k-15k | 0.50-0.82 | 40% | 28% | 32% |
| 51-75 | 15k-23k | 1.0 | 44% | 24% | 32% |
| 76-100 | 24k-32k | 1.0 | 40% | 16% | 44% |
| 101-125 | 33k-40k | 1.0 | 12% | 60% | 28% |

Conclusion: three runs (v2, v3, v4) with different caps / rewards / environments all get worse as the
residual takes effect. With a real-time sim (~10 steps/s, ~130 episodes per 40k steps) SAC does not
get enough data to learn a correction that beats MPPI + prediction. Residual RL paused - decision
needed (see options in the chat / below).

Resume (continues from the latest checkpoint + replay buffer; Ctrl+C saves again):
```bash
source ~/turtlebot3_ws_test2/install/setup.bash && source /usr/share/gazebo/setup.sh
cd ~/turtlebot3_ws_test2/src/tb3_predictive_nav
python3 scripts/train_residual.py --steps 100000 --run sac_v4 --resume
```
Do not run the main / test3 benchmark suites at the same time (their cleanup kills all Gazebo).

## Next steps
1. ~~Smoke test #3~~ done. (≈ 8 min) — check every episode runs at ~9 steps/s (no "few steps, long elapsed"):
   ```bash
   source ~/turtlebot3_ws_test2/install/setup.bash && source /usr/share/gazebo/setup.sh
   cd ~/turtlebot3_ws_test2/src/tb3_predictive_nav
   python3 scripts/train_residual.py --steps 3000 --run smoke --checkpoint-every 1000 --ramp-steps 1000
   ```
2. Full training (~3–4 h, resumable with `--resume`; Ctrl+C saves a checkpoint):
   ```bash
   python3 scripts/train_residual.py --steps 100000 --run sac_v1
   tensorboard --logdir results/rl/sac_v1/tb      # optional
   ```
3. Paired evaluation on 50 unseen episodes:
   ```bash
   python3 scripts/eval_residual.py --model results/rl/sac_v4/final.zip --episodes 50
   ```
4. Add controller `mppi_pred_rl` to `scripts/run_week7_sim_suite.py`
   (`week6_pred.launch.py residual_mode:=policy residual_model:=<final.zip>`) and run the
   4 scenarios × 50 runs for the benchmark table.
5. Real-robot hook in `launch/real_predictive_nav.launch.py` (`residual_mode`, `residual_model`,
   safety-filter remap, real limits 0.18 / −0.16 / 1.6) — test only with the user present.

All training/eval sims run in isolated local-only ROS domains (88/89) and cannot reach the real robot.
Dependencies (installed with `pip3 install --user`): torch 2.5.1 (CPU), stable-baselines3 2.4.1,
gymnasium 1.0.0, numpy pinned at 1.26.4.

## Option 1: automatic tuning of MPPI + prediction + safety filter (`scripts/tune_nav.py`)
Chosen 15 Dec 2026 instead of more RL. Optuna TPE over 9 parameters (MPPI CostCritic / PathFollow /
PreferForward weights, temperature, local inflation radius + cost scaling, predictor cost_far and
horizon, safety-filter dyn_safe_dist). Each trial = 30 randomized episodes (seeds 300000-300029, the
fixed RL environment, zero residual), score = success - 2 x collision. Two workers in parallel
(domains 90/91), study in `results/tune/tune_v1/study.db` (resumable).

Interim (30 trials; laptop shut down 15 Dec ~17:27, resumed 16 Dec 07:30 for 10 more trials):

| trial | score | success | collision | timeout |
|---|---|---|---|---|
| 0 = current config | 0.77 | 83% | 3% | 13% |
| 23 (best) | 0.93 | 93% | 0% | 7% |
| 18 | 0.90 | 90% | 0% | 10% |

Best trials agree on: dyn_safe_dist ~0.20 (was 0.235), prediction horizon ~1.4-1.6 s (was 2.0),
lower predictor cost_far ~65-100 (was 130), higher PathFollow (~15-18, was 12) and PreferForward
(~5.5, was 3.5) weights, lower temperature (~0.15-0.25).
7 trials failed (worker-0 sim did not come up, stale Fast DDS SHM locks; retried / skipped).
Next: held-out validation (default + top 3, 60 episodes, seeds 400000+), chained automatically:
`python3 scripts/tune_nav.py --study tune_v1 --validate 3 --episodes 60 --seed-offset 400000`.
Not applied to the default config yet - needs the user's decision after validation.

### Final result (16 Dec 2026)
Search finished: 33 trials complete, 9 failed (sim did not start; no effect on scored trials).
Top 5 on the tuning seeds: #23 0.93, #41 0.93, #18 0.90, #39 0.90, #34 0.87.

Held-out validation: 60 new episodes (seeds 400000-400059), same seeds for every candidate
(`results/tune/tune_v1/validate_400000.csv`):

| config | success | collision | timeout | mean time (success) | score |
|---|---|---|---|---|---|
| current default | 46.7% | 25.0% | 28.3% | 22.1 s | -0.03 |
| current default (re-run) | 48.3% | 20.0% | 31.7% | 21.9 s | 0.08 |
| **trial 23** | **96.7%** | **0.0%** | **3.3%** | **18.1 s** | **0.97** |
| trial 18 | 88.3% | 3.3% | 8.3% | 19.9 s | 0.82 |
| trial 41 | 85.0% | 6.7% | 8.3% | 17.4 s | 0.72 |

- The default was re-run because its score was far below earlier tests (75-83%); the re-run confirmed it.
  The overall rates are stable, but single episodes are not deterministic: only 27/60 had the same outcome in both runs.
- Trial 23 succeeded on all 30 episodes the default failed (first run) and failed none that the default passed.

**Recommended config = trial 23** (vs default):
cost_critic_w 2.105 (2.5), path_follow_w 17.71 (12), prefer_fwd_w 5.49 (3.5), temperature 0.156 (0.3),
inflation_radius 0.212 (0.24), cost_scaling_factor 12.57 (10), predictor cost_far 77.3 (130),
dyn_safe_dist 0.199 (0.235), horizon_sec 1.38 (2.0). Params file:
`results/tune/tune_v1/trial_023/params.yaml`.

Not applied yet; the user decides. Suggested next steps: (1) apply to `config/nav2_mppi_pred.yaml` on
test2, (2) 4-scenario benchmark (`run_week7_sim_suite.py`) vs the 600-run table, (3) port to the real
config (keep real speed limits) and test on the robot with the user present.

## GUI test with the main-branch goal evaluator (16 Dec 2026) -> re-tuning (`tune_v2`)
Harder arena: static obstacles plus 5 cylinders bouncing at 0.08-0.20 m/s (seed 505), 20 goals from
`config/week2_sim_goals.yaml` (`results/gui_tests/`):

| config | success | collisions | timeout | mean time |
|---|---|---|---|---|
| default | 15/20 | 4 | 1 | 22.9 s |
| trial 23 | 14/20 | 6 | 0 | 16.6 s |

Trial 23 is faster but not safer here. The tuning episodes already had static obstacles and
bouncing cylinders (trial 23 went 25/25 on the bounce episodes in validation), so the gap comes
from the episode protocol. The goal evaluator chains fixed goals with set headings, near walls and
obstacles, and the robot starts where the last goal ended while the cylinders keep moving.

`tune_v2` therefore scores each candidate directly with the goal evaluator (`tune_nav.py --bench`):
2 arenas (`dense_bounce`: 5 bouncing cylinders; `static_patrol`: static obstacles plus 3 patrolling
cylinders) x 20 goals, obstacle seed 1001. Score = success - 2 x collision over the 40 goals.
Warm start: the default plus the 4 best tune_v1 trials. 2 workers x 15 trials, then held-out
validation of the default plus the top 3 on seeds 303 and 505 (80 goals each).
Chain script: `results/tune/tune_v2/run_chain.sh`.

### tune_v2 result (17 Dec 2026): no candidate beats the default
30 trials complete, 2 failed (interrupted by a laptop shutdown, re-queued). Score on the tuning seed
(1001, 40 goals): best #20 0.60, #1 (= tune_v1 #23) 0.50, #15 0.50; default 0.325; median 0.325.

Held-out validation on seeds 303 and 505 (2 arenas x 2 seeds x 20 goals = 80 goals each,
`validate_bench_303_505.csv`):

| config | success | collision | timeout | mean time | score |
|---|---|---|---|---|---|
| **default** | 76.2% | **10.0%** | 13.8% | 18.8 s | **0.56** |
| #15 | **78.8%** | 12.5% | 8.8% | 15.3 s | 0.54 |
| #1 (tune_v1 #23) | 75.0% | 13.8% | 11.2% | **14.0 s** | 0.48 |
| #20 (tuning best) | 75.0% | 16.2% | 8.8% | 16.5 s | 0.43 |

Conclusion: in the goal-evaluator protocol the differences are within noise. 40 goals per trial gives
roughly +/-0.2 score noise: the default moved from 0.33 (tuning seed) to 0.56 (held out), and the
tuning best moved from 0.60 to 0.43. The tuned configs are 15-25% faster at the same success rate
but have slightly more collisions. The remaining ~10-15% collisions are not fixable by these 9
parameters. **Keep the default config.** Next ideas: analyse what the collisions are (robot moving
vs. stopped and hit by a bouncing cylinder), and check whether the evaluator's 0.125 m LiDAR rule
counts obstacles that hit a stationary robot.

## Real robot, no premapping (17-18 Dec 2026) and tune_v3 — status at conclusion (22 Dec 2026)

### What runs on the robot now (`real_predictive_nav.launch.py slam:=true`)
| Area | Current state |
|---|---|
| Mapping | No premapping: live Cartographer (`config/tb3_slam_dynamic.lua`, forgets moving people faster, 1 s odom TF wait) |
| Wi-Fi | Robot on ROS domain 31, `domain_bridge` on the laptop (`config/robot_bridge.yaml`, `bridge:=true`) sends each topic once |
| Control | 20 Hz (= /odom rate), light MPPI 550 x 40 x 0.05 s; SLAM-mode transform_tolerance 1.0 s |
| Margins | robot_radius 0.105, inflation 0.14, costmaps 2.5 cm, global planner radius 0.09; safety filter 0.16 / 0.14 / 0.12 m (0.12 = LiDAR floor) |
| Moving obstacles | only tracks with speed >= 0.08 m/s AND travelled >= 0.20 m (`min_moving_speed`, `min_moving_travel`); LiDAR jitter made boxes / table legs "moving" |
| Safety | `keyboard_estop` (SPACE stop, r release, Ctrl+C sends zero); filter logs override rate every 2 s |
| Tools | `scripts/check_latency.py`, `scripts/sim_quick_check.sh`, `scripts/candidate_to_real.py` |

Real-robot problems found and fixed, in order: laptop firewall (ufw) blocked the Pi; OpenCR motor power
(bringup "Failed connection with Devices"); Cartographer map->odom lag aborted goals; people baked into
the live map; 30 Hz overloaded the CPU on battery; Wi-Fi choked by per-subscriber DDS copies (scan
0.5-2 Hz, TF 3-6 s late) -> bridge; static objects tracked as moving -> speed + travel rule; 5 cm
costmap cells closed real gaps between boxes -> 2.5 cm.

Open hardware note: the laptop often ran on battery (`/sys/class/power_supply/ADP1/online` = 0), which
throttles the CPU and causes missed control cycles. Run tests with the charger connected.

### tune_v3 (real config in simulation, unknown environments, "fastest" score)
Set-up: `tune_nav.py --v3`, base `config/nav2_mppi_pred_simreal.yaml`, walls-only map, arenas
`arena_gaps.world` (0.34 / 0.40 m gaps) + clutter (4 boxes, 4 bouncing cylinders), 32 goals per
candidate, score = success 1 (+ <= 0.5 speed bonus), collision -2.

**Incomplete**: stopped on 18 Dec at 16:43 (laptop shut down) after 9 of 28 trials; held-out validation
did not run. Results so far (tuning seed only, one run each - not validated):

| candidate | score | success | collision | timeout | mean time |
|---|---|---|---|---|---|
| **#7** | **+0.60** | **66%** | **16%** | 19% | 14.9 s |
| #5 | +0.01 | 47% | 31% | 22% | 16.4 s |
| #8 | -0.05 | 38% | 28% | 34% | 15.9 s |
| #0 = current real config | -0.60 | 25% | 47% | 28% | 17.2 s |

#7 vs current: stronger path-follow (19.8) and goal (18.5) weights, less steering noise (wz_std 0.28),
lower temperature (0.20), inflation 0.113 / cost scaling 14.5, prediction horizon 1.08 s / cost_far 94,
safety filter dyn 0.165 / stat 0.162. Real config ready: `config/real_candidates/tune_v3_trial007.yaml`
(+ launch args printed by `scripts/candidate_to_real.py 7`). **Not yet tested on the robot.**

### Next steps (when resumed)
1. Resume tune_v3 (rerun the worker commands of `results/tune/tune_v3/run_chain.sh`; trials 9-10 are
   marked FAIL) and run the held-out validation, or validate #7 directly:
   `tune_nav.py --study tune_v3 --v3 --bench-seeds 303 505 --validate 1`.
2. A/B test on the robot: current config vs #7, same start-relative goals
   (`config/slam_relative_goals.yaml`), charger connected, tuning paused.
3. Only then adopt the winner as the real default; `main` is untouched until the user decides.

### tune_v3 held-out re-test (22 Dec 2026)
Current real config vs candidate #7, 64 goals each on obstacle layouts the search never saw
(seeds 303/505; gaps + clutter arenas, 16 goals per arena per seed).

| Config | Success | Collision | Timeout | Mean time | Score |
|---|---|---|---|---|---|
| Current real config | 39% | 50% | 11% | 19.9 s | -0.49 |
| **#7** | **55%** | **27%** | 19% | **16.7 s** | **+0.21** |

Per arena (success / collision / timeout out of 32):
- gaps: current 14/12/6, #7 13/9/10 (about even; #7 trades collisions for timeouts)
- clutter: current 11/20/1, #7 22/8/2 (clear win for #7)

Conclusion: #7 holds up on new layouts (collisions roughly halved, ~16% faster), the gain comes
mostly from the clutter arena. Narrow gaps remain hard for both. Next: real-robot A/B
(current vs `config/real_candidates/tune_v3_trial007.yaml`) with the user present.

### tune_v3 complete (22 Dec 2026)
Search finished (28 trials). Held-out re-test, seeds 303/505, 64 goals each:

| Config | Success | Collision | Timeout | Mean time | Score | gaps s/c/t | clutter s/c/t |
|---|---|---|---|---|---|---|---|
| Current real config | 39% | 50% | 11% | 19.9 s | -0.49 | 14/12/6 | 11/20/1 |
| #7 (search best, +0.60) | 55% | 27% | 19% | 16.7 s | +0.21 | 13/9/10 | 22/8/2 |
| #11 (search +0.41) | 44% | 30% | 27% | 17.3 s | -0.00 | 12/3/17 | 16/16/0 |
| #27 (search +0.28) | 53% | 20% | 27% | 17.6 s | +0.31 | 14/5/13 | 20/8/4 |

Over all 96 goals (search + re-test) #7 and #27 are practically tied (#7 ~+0.34, 23% collisions;
#27 ~+0.30, 21% collisions). #7 reaches more goals and is faster; #27 hits boxes in the gaps arena
less (5 vs 9 of 32) but times out more. Both beat the current config clearly. Real configs:
`config/real_candidates/tune_v3_trial007.yaml`, `tune_v3_trial027.yaml`.

## Wide-gap arena + body-contact collisions (23 Dec 2026)
Arena `arena_gaps_wide.world` (gaps 0.40 / 0.45 m, 2 patrolling cylinders), seeds 303/505, 16 goals each,
`goal_evaluator --collision-mode body` (collision = robot body (r 0.105) within 1 cm of a box/wall/cylinder,
Gazebo ground truth; LiDAR < 0.125 m logged as near_miss). Run headless, nice 19, 4 cores.

| Config | Success | Collision | Timeout | Near-miss | Mean time |
|---|---|---|---|---|---|
| current real config | 18/32 | 5 | 9 | 17 | 30.0 s |
| #7 | 18/32 | 7 | 7 | 11 | 22.4 s |
| #27 | 15/32 | 4 | 13 | 7 | 24.4 s |
| #7 + narrow mode + centring inflation | 17/32 | 6 | 9 | 12 | 25.0 s |

- No config is clearly better at 32 goals; #7 is fastest. Narrow mode gives nothing once gaps are 0.40 m+.
- Collisions are grazes (body clearance 0.007-0.010 m, a few slightly negative), mostly mid-route.
- Timeouts: the robot usually travelled 2-6 m in 60 s for a ~2.5 m goal, i.e. it dithers / turns back
  in front of the gaps (cylinders patrol through them) rather than being blocked by the gap width.
- 4 timeouts of #27 (seed 505) had 0 m path: the stuck-after-reset harness glitch, not navigation.

## Real robot 23 Dec 2026: hesitating in front of boxes (fix cbc0371, not yet tested on the robot)
- Network: phone hotspot "Test_c" gave 0.2-1.4 s RTT / 40 % loss -> stale TF, RViz errors. ufw blocked DDS
  (domain 31 ports) after the network change; fix: `sudo ufw allow proto udp to any port 14900:15399`.
  Laptop-hotspot option (TB3_Lab, netplan file 60-tb3-hotspot.yaml on the Pi) was being set up.
- Run 18:44 (#7, static boxes only, tracks 0): 8/24 goals, 12 aborts; filter overrode up to 100 % of ticks with
  full stops; controller missed 3160 cycles (laptop in power-saver).
- Cause: planner radius 0.09 + tiny inflation routed through 0.2-0.3 m box gaps the filter (stat_safe 0.16)
  refuses; 1 Hz replanning flip-flopped gap vs around.
- Fix (real configs only): global robot_radius = stat_safe_dist (0.14 / 0.16 / 0.19), global inflation 0.35 @ 5,
  local inflation 0.25; new BT navigate_to_pose_commit.xml (real default via bt_xml arg): replan only on goal
  change, blocked path, or every 5 s. Sim check: BT loads and drives.
- Next: re-test on the robot (performance power profile), A = current vs B = #7.

## 24 Dec 2026: sim check of the box-gap fix (wide-gap arena, #7, 32 goals each, body-contact collisions)
| Variant | Success | Contacts | Near-miss | Timeout | Mean time |
|---|---|---|---|---|---|
| #7 as tuned (planner r 0.09, inflation 0.113) | 18 | 7 | 11 | 7 | 22.4 s |
| commit BT only | 14 | 4 | 11 | 14 | 22.7 s |
| planner r 0.16 + inflation 0.35@5 + local 0.25 + commit BT (cbc0371) | 15 | 5 | 12 | 12 | 28.2 s |
| planner r 0.12 + inflation 0.35@5 + local 0.25 + commit BT | 18 | 2 | 3 | 12 | 24.1 s |
| planner r 0.12 + inflation 0.35@5 + local 0.25 + original BT | 19 | 3 | 7 | 10 | 26.4 s |
- More room around boxes cuts contacts 7 -> 2-3. Planner radius 0.16 closes 0.40 m gaps (planner failures).
- Commit-to-route BT on its own doubles timeouts (keeps pushing at a blocked route). Kept as option only.
- Real configs now: planner r 0.12, global inflation 0.35@5, local 0.25, original BT (default bt_xml).

## 24 Dec 2026 (later): simulator clock + MPPI speed
- **Sim clock fix**: Gazebo published /clock at 10 Hz (gazebo_ros default), so with use_sim_time the safety
  filter (30 Hz), MPPI (20 Hz) and smoother only acted in 10 Hz steps -> robot got /cmd_vel at 9.6 Hz (jerky).
  New `config/gazebo_params.yaml` (publish_rate 100) passed to gzserver in `sim_arena.launch.py` (scoped group):
  /clock 92 Hz, /cmd_vel 28 Hz. All earlier sim results/tuning ran with the 10 Hz clock. Real robot unaffected.
- **Slow driving**: MPPI itself chose slow speeds (median 0.066 m/s) with #7's tuned vx_std 0.093 / wz_std 0.28.
  Live change to vx_std 0.2 / wz_std 0.4: median 0.18 m/s, mean 0.13 (was 0.065), >0.15 m/s 73 % of the time.
  Saved as `results/gapwide/t7_mid_fast.yaml`. NOT yet validated for contacts and NOT in the robot configs.
- `scripts/sim_view.sh` now has arena `gaps_wide` and env `EXTRA_LAUNCH`.
- Next: quiet 32-goal comparison at 100 Hz clock: t7_mid vs t7_mid_fast (wide-gap arena, body contact);
  if contacts do not rise, put vx_std 0.2 / wz_std 0.4 into config/real_candidates/tune_v3_trial007.yaml.
  Then: waiting too long in front of obstacles (filter full stops), then robot re-test.

## 26 Dec 2026: walls / boxes mistaken for moving obstacles
- Cause: the tracker followed the centre of the visible wall piece (slides as the robot drives), and scans were
  placed with the newest pose instead of the pose at scan time. A false track became a disc of up to 0.32 m radius.
- Fix in `obstacle_detector.py` (`motion_check`, default on, no map needed): compare with the scans 1 s / 2 s ago;
  keep objects standing where space was empty, drop those already there; hidden before = only if fully in view.
  Scan-time pose; scans without a pose within 0.25 s are skipped with a warning. Robot launch: `motion_check:=false` = off.
- Offline test `scripts/test_wall_tracks.py` (~7 s): scans with a false moving obstacle 12-76 % -> 0-0.7 %;
  real cylinder within 1 m recognised 38-46 % -> 62-75 %.
- Full sim (t7_mid_fast, wide gaps, `results/gapwide/run_walls.sh`), STOPPED EARLY by request:

| Run (16 goals) | Reached | Contacts | Timeouts | False moving obstacle | Cylinder < 1 m seen |
|---|---|---|---|---|---|
| old, seed 303 (GUI, 6 cores) | 14 | 1 | 1 | not recorded | - |
| new, seed 303 | 13 | 0 | 3 | 0.1 % | 52 % |
| old, seed 505 | 10 | 4 | 2 | 8.3 % | 46 % |
| new, seed 505 | incomplete | - | - | 0 % | 56 % |

- False tracks are confirmed gone; whether goals / time improve is NOT shown yet. Not tested on the robot.
- Another simulator (workspace turtlebot3_ws_test_combo, domain 52) overlapped the last runs.
- Offline, a travel limit of 0.1 m instead of 0.2 m halves the recognition delay (2 -> 1 s) at ~0 false tracks: to try.
- Next: rerun `results/gapwide/run_walls.sh` (it repeats only new seed 505), the user's other observed flaws,
  waiting too long at obstacles, vx_std 0.2 into the #7 robot config, robot re-test.

## 28 Dec 2026: wall fix confirmed in full sim; sliding rule does not help
| 32 goals (seeds 303/505, t7_mid_fast) | Reached | Contacts | Timeouts | Near-miss | Mean time |
|---|---|---|---|---|---|
| old detector (303 = GUI run) | 24 | 5 | 3 | 5 | - |
| motion check (`wallnew`) | 25 | 1 | 6 | 4 | 20.4 s |
| + safety filter `allow_sliding` (`slide`) | 24 | 2 | 6 | 8 | 21.3 s |
- `allow_sliding` (inside stat_safe_dist, allow commands that do not get closer) fixes a real flaw in isolation, but
  gives no gain in full sim and more near-misses: stays OFF by default (also on the robot).
- Timeouts: robot drives 1.5-7 m in 60 s, i.e. it turns back / detours rather than standing still all the time.
- Filter windows with a tracked moving obstacle hold ~2/3 of all overrides (slide: 5626 of 7994): look there next.

### 28 Dec 2026 (later): why goals time out, from full recordings (`record_run.py`, `analyse_run.py`, `stops.py`)
Correction to the note above: the robot DOES stand still for long stretches (25% of the recorded run), and only ~10% of that
is due to a moving cylinder. Causes: (1) parked 0.2-0.3 m beside the goal (PathAngle / GoalAngle critics switch at 0.5 / 0.4 m);
(2) at gap corners MPPI wants ~0.14 m clearance, the filter 0.162 m -> held for up to 50 s; (3) moving cylinders were recognised
late (0.2 m travel gate) -> both contacts of `fit`.
| t7_mid_fast + ... (seeds 505, 303) | Goals | Reached | Contacts | Timeouts | Near-miss |
|---|---|---|---|---|---|
| nothing (`wallnew`, `rec`) | 48 | 38 | 1 | 9 | 7 |
| `t7_fit`: stat_safe_dist 0.14, GoalAngle threshold 0.18 | 32 | 29 | 2 | 1 | 13 |
| `t7_fit2`: + travel gate 0.1 m, PathAngle threshold 0.18 | 32 | 31 | 0 | 1 | 12 |
Settings were chosen on these seeds, so checked on unseen seeds 707 / 808 (`replay_contacts.py` for the contacts):
| Unseen seeds, 32 goals each | Reached | Contacts | Timeouts | Near-miss | Mean time, all goals |
|---|---|---|---|---|---|
| old settings (`oldval`) | 26 | 2 | 4 | 3 | 27.3 s |
| `t7_fit2` (`fit2val`) | 28 | 4 | 0 | 14 | 20.9 s |
Timeout gain confirmed; contact rate not shown to be equal (all runs: old 3/80, fit2 4/64). All 6 contacts here (old and new) are
the same case: a cylinder that never yields squeezes the robot against a box / wall; it was tracked as moving in time, and none
is a contact with a box. Filter and MPPI pull in opposite directions there. Next: leave the squeeze early. Not in the robot configs.
Sim note: AMCL is 3-9 cm off here (map -> odom), so compare routes with boxes in the odom frame.
