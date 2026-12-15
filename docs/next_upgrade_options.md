# Next Upgrade Options

## What the latest randomized runs show

The 20 held-out paired episodes produced these results:

| Scenario | Controller | Success | Collisions | Mean time on successes | Mean successful path |
|---|---|---:|---:|---:|---:|
| Moving | MPPI | 22.2% | 77.8% | 6.2 s | 1.11 m |
| Moving | MPPI + prediction (1.5 s) | 88.9% | 11.1% | 20.9 s | 3.07 m |
| Fixed + moving | MPPI | 54.5% | 45.5% | 10.3 s | 1.80 m |
| Fixed + moving | MPPI + prediction (1.5 s) | 81.8% | 0.0% | 18.8 s | 2.81 m |

Prediction substantially reduced collisions, but the controller often takes longer and travels farther. There is one held-out moving collision under prediction, so the remaining issue is prediction quality and safe-but-efficient action selection.

## Ranked upgrades

### 1. Make obstacle forecasts match obstacle motion (recommended next)

`obstacle_predictor.py` currently projects each track forward at constant velocity and stops the projection when it hits mapped static occupancy. The simulator's `moving_obstacles.py` can reflect obstacles off arena walls and boxes, reverse patrol direction at lane endpoints, and resolve obstacle-obstacle bounces. A straight-line forecast becomes wrong around these events. A longer horizon can then add delay or unnecessary detours without adding useful foresight.

Compare three predictor variants on the same generated episodes:

1. Existing constant-velocity forecast.
2. Constant velocity with a shorter trusted horizon and uncertainty growth.
3. Reflection-aware forecasts for wall and fixed-box bounces, with uncertainty growth near predicted interaction points.

Use only estimated tracks at runtime; use simulator ground truth only for evaluation. Report position prediction error separately from navigation outcomes. Begin with `moving` and `both` cases and run a new held-out seed set after choosing the variant.

### 2. Reduce the detour and timeout cost of prediction

The safety filter rolls out 73 velocity candidates over 1.45 s and scores safe candidates mainly by deviation from Nav2's requested velocity, with small terms for clearance and forward speed. Add a measured path-progress term and log each safety-filter intervention. Then sweep the progress weight and `dyn_safe_dist` around the current value, keeping collision rate as the primary constraint and time/path as the optimization target.

This should help distinguish necessary avoidance from excessive braking or route oscillation. Do not lower the hard collision guard just to improve time; first establish an equal or lower collision rate on tuning seeds.

### 3. Improve MPPI search density

The current config uses batch size 800, 40 time steps, 0.05 s model steps, and one MPPI iteration. Benchmark batch sizes such as 800, 1200, and 1600 after measuring controller CPU load and missed control deadlines. The Humble MPPI reference recommends keeping `iteration_count` at 1 and increasing the trajectory batch when more search quality is needed; its example batch sizes are guidance, not a guarantee for this Burger or machine. [Nav2 Humble MPPI reference](https://api.nav2.org/nav2-humble/html/md_nav2_mppi_controller_README.html)

### 4. Strengthen the evaluation distribution

Current adaptation episodes randomize obstacle seed, number, speed, mode, scenario, and goal, but the robot start remains fixed. Extend the episode manifest to sample valid start/goal pairs, ensure no initial overlaps, balance scenario counts, and add held-out combinations such as faster obstacles and denser scenes. Keep every controller paired on the same manifest. Report confidence intervals and separate collision, timeout, and other navigation failures.

This improves confidence in any claimed gain; it does not directly improve the controller.

### 5. Defer learned policies until model-based improvements plateau

The current predictive stack already has a strong held-out collision reduction. Before RL or imitation learning, fix the forecast mismatch and speed penalty above. A learned policy would otherwise inherit noisy forecasts and difficult-to-interpret timeout behavior, while increasing training and sim-to-real work.

## Proposed next experiment

Implement forecast-error and safety-filter-intervention logging first. Add a reflection-aware predictor as an optional mode while leaving the current predictor as the baseline. Compare both variants on identical randomized tuning episodes, and select using collision rate first, then success, clearance, time, and path length. Freeze the choice and run a new held-out set. Keep the current 1.5 s horizon as the starting value rather than assuming it is optimal; the horizon sweep had only 10 episodes.

## Reflection-aware forecast pilot (15 Dec 2026)

Implemented optional `prediction_mode:=reflect` in `obstacle_predictor.py` and wired it through `week6_pred.launch.py` and `run_randomized_sim.py`. Linear mode retains the old behavior. Reflection mode detects static-map occupancy during rollout and reverses the likely velocity component, adding 0.06 m forecast-radius inflation after a reflection. The safety filter now emits five-second command-intervention summaries. The runner waits two seconds after a goal so future-forecast samples can mature.

On 10 matched tuning episodes (7 moving, 3 fixed + moving), linear achieved 9/10 successes and 0 collisions; reflection achieved 8/10 successes and 1 collision. Both modes succeeded on all seven moving-only episodes. Reflection had shorter moving-only successful time (12.6 s vs. 14.3 s) and path (1.94 m vs. 2.16 m), with higher mean clearance (0.272 m vs. 0.255 m). On the three combined cases reflection had one collision, while linear had one timeout. This sample is too small to promote reflection as the default; linear remains the default.

The safety-filter telemetry shows interventions can be frequent (one sample window was 69/94 commands), which supports measuring its progress-versus-clearance tradeoff next. The new forecast-error logger currently reports unexpectedly high 0.5–1.5 s MAE (roughly 0.7–1.1 m) even for matched straight-moving samples. Treat those error values as unvalidated until the forecast/ground-truth timestamp and association scoring are debugged; they were not used to choose a mode. Episode manifests, summaries, and intervention aggregates are under `results/adaptation/reflection/`.
