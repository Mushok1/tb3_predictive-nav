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

Decision rule for `sac_v3`: by 40k steps the success rate over the last 50 must be close to the
baseline (~90%) with collisions <= ~10%; otherwise fall back to the conservative alternative
(only allow the residual to *slow down / steer away*, i.e. dv <= 0) or drop residual RL.

Resume (continues from the latest checkpoint + replay buffer; Ctrl+C saves again):
```bash
source ~/turtlebot3_ws_test2/install/setup.bash && source /usr/share/gazebo/setup.sh
cd ~/turtlebot3_ws_test2/src/tb3_predictive_nav
python3 scripts/train_residual.py --steps 100000 --run sac_v3 --resume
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
   python3 scripts/eval_residual.py --model results/rl/sac_v3/final.zip --episodes 50
   ```
4. Add controller `mppi_pred_rl` to `scripts/run_week7_sim_suite.py`
   (`week6_pred.launch.py residual_mode:=policy residual_model:=<final.zip>`) and run the
   4 scenarios × 50 runs for the benchmark table.
5. Real-robot hook in `launch/real_predictive_nav.launch.py` (`residual_mode`, `residual_model`,
   safety-filter remap, real limits 0.18 / −0.16 / 1.6) — test only with the user present.

All training/eval sims run in isolated local-only ROS domains (88/89) and cannot reach the real robot.
Dependencies (installed with `pip3 install --user`): torch 2.5.1 (CPU), stable-baselines3 2.4.1,
gymnasium 1.0.0, numpy pinned at 1.26.4.
