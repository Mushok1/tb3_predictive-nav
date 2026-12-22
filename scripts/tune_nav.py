#!/usr/bin/env python3
"""Tune Nav2 MPPI + prediction + safety-filter parameters on randomized dynamic episodes (Optuna).

Each trial: write a params YAML (copy of config/nav2_mppi_pred.yaml with the sampled values, plus
obstacle_predictor / predictive_safety_filter sections), launch the headless sim in an isolated ROS
domain, run the same --episodes randomized episodes (ResidualNavEnv with zero residual = plain
MPPI + prediction + safety filter), score = success_rate - 2 * collision_rate.
Trial 0 is always the current default configuration.

The study is stored in SQLite, so several workers can run in parallel and runs are resumable:
  python3 scripts/tune_nav.py --study tune_v1 --worker 0 --trials 20 &
  python3 scripts/tune_nav.py --study tune_v1 --worker 1 --trials 20 &
Validate the best configurations on held-out seeds:
  python3 scripts/tune_nav.py --study tune_v1 --validate 3 --episodes 60 --seed-offset 400000

Outputs: results/tune/<study>/ (study.db, trial_<n>/params.yaml + episodes.csv + sim.log)
"""

import argparse
import copy
import csv
import os
import sys
import time
from pathlib import Path

import numpy as np
import yaml

PKG_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from eval_residual import run_episode  # noqa: E402
from train_residual import kill_sim, launch_sim  # noqa: E402

BASE_YAML = PKG_DIR / 'config' / 'nav2_mppi_pred.yaml'

# name: (yaml path or launch arg, low, high, default)
SPACE = {
    'cost_critic_w':   (('controller_server', 'FollowPath', 'CostCritic', 'cost_weight'), 1.0, 8.0, 2.5),
    'path_follow_w':   (('controller_server', 'FollowPath', 'PathFollowCritic', 'cost_weight'), 4.0, 20.0, 12.0),
    'prefer_fwd_w':    (('controller_server', 'FollowPath', 'PreferForwardCritic', 'cost_weight'), 1.0, 8.0, 3.5),
    'temperature':     (('controller_server', 'FollowPath', 'temperature'), 0.1, 0.6, 0.3),
    'inflation_r':     (('local_costmap', 'local_costmap', 'inflation_layer', 'inflation_radius'), 0.18, 0.35, 0.24),
    'cost_scaling':    (('local_costmap', 'local_costmap', 'inflation_layer', 'cost_scaling_factor'), 3.0, 15.0, 10.0),
    'pred_cost_far':   (('obstacle_predictor', 'cost_far'), 60.0, 220.0, 130.0),
    'dyn_safe_dist':   (('predictive_safety_filter', 'dyn_safe_dist'), 0.18, 0.32, 0.235),
    'horizon_sec':     ('launch:horizon_sec', 1.0, 3.0, 2.0),
}


def _node_params(doc: dict, path):
    """Return the ros__parameters dict + remaining key path for a dotted parameter path."""
    if path[0] in ('local_costmap', 'global_costmap'):
        node = doc.setdefault(path[0], {}).setdefault(path[0], {})
        rest = path[2:]
    else:
        node = doc.setdefault(path[0], {})
        rest = path[1:]
    return node.setdefault('ros__parameters', {}), rest


def write_params(values: dict, out: Path) -> list:
    doc = yaml.safe_load(BASE_YAML.read_text())
    doc = copy.deepcopy(doc)
    launch_args = []
    for name, val in values.items():
        path = SPACE[name][0]
        if isinstance(path, str):
            launch_args.append(f'{path.split(":", 1)[1]}:={val:.4f}')
            continue
        for one in (path if isinstance(path, list) else [path]):
            params, rest = _node_params(doc, one)
            d = params
            for k in rest[:-1]:
                if k not in d:
                    raise KeyError(f'{name}: {k} not in {BASE_YAML.name}')
                d = d[k]
            d[rest[-1]] = float(val)
    out.write_text(yaml.safe_dump(doc, sort_keys=False))
    return [f'params_file:={out}'] + launch_args


def evaluate(values: dict, trial_dir: Path, domain: int, seeds) -> dict:
    """Run the episodes for one configuration; returns summary dict (raises if the sim fails)."""
    from tb3_predictive_nav.residual_env import ResidualNavEnv

    trial_dir.mkdir(parents=True, exist_ok=True)
    extra = write_params(values, trial_dir / 'params.yaml')
    sim = launch_sim(domain, trial_dir / 'sim.log', extra)
    rows = []
    env = None
    try:
        env = ResidualNavEnv(seed=seeds[0])
        if not env.wait_until_ready(timeout=180.0):
            raise RuntimeError('sim stack not ready within 180 s')
        with (trial_dir / 'episodes.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seed', 'outcome', 'elapsed', 'min_clearance', 'obstacles', 'mode', 'max_speed'])
            for seed in seeds:
                r = run_episode(env, seed, None)
                rows.append(r)
                w.writerow([seed, r['outcome'], r['elapsed'], r['min_clearance'], r['obstacles'],
                            r['mode'], r['max_speed']])
                f.flush()
    finally:
        if env is not None:
            try:
                env.close()
            except Exception:  # noqa: BLE001
                pass
        kill_sim(sim)
    out = [r['outcome'] for r in rows]
    n = len(out)
    succ_t = [r['elapsed'] for r in rows if r['outcome'] == 'success']
    return dict(n=n, success=out.count('success') / n, collision=out.count('collision') / n,
                timeout=out.count('timeout') / n,
                mean_time=float(np.mean(succ_t)) if succ_t else float('nan'),
                score=out.count('success') / n - 2.0 * out.count('collision') / n)


# --bench mode: score with the main-branch goal evaluator (fixed goal list, chained goals, collision
# abort, sim reset after failures) in benchmark-style arenas.  Obstacle seeds differ from the
# week-7 benchmark (202/303/404) and the GUI test (505) so those stay held out.
BENCH_SCENARIOS = {
    'dense_bounce': dict(scenario='both', num_obstacles='5', mode='bounce', min_speed='0.08', max_speed='0.20'),
    'static_patrol': dict(scenario='both', num_obstacles='3', mode='patrol', min_speed='0.05', max_speed='0.20'),
}

SCORE_MODE = 'safe'

# --v3 (18 Dec 2026): tune the REAL-robot config (config/nav2_mppi_pred_simreal.yaml, generated by
# scripts/make_simreal_config.py) for speed in UNKNOWN environments: the map has walls only, boxes
# must be found by LiDAR. Arenas: narrow gaps (0.34 / 0.40 m) and the cluttered 3x3 arena.
BENCH3_SCENARIOS = {
    'gaps': dict(scenario='both', world='arena_gaps.world', map='walls_only', world_preset='gaps',
                 num_obstacles='2', mode='patrol', min_speed='0.08', max_speed='0.20',
                 _goals_file='gaps_sim_goals.yaml', _goals=16),
    'clutter': dict(scenario='both', map='walls_only', num_obstacles='4', mode='bounce',
                    min_speed='0.08', max_speed='0.20', _goals=16),
}
_FP = ('controller_server', 'FollowPath')
SPACE3 = {
    'cost_critic_w':  ((*_FP, 'CostCritic', 'cost_weight'), 1.0, 8.0, 2.8),
    'path_follow_w':  ((*_FP, 'PathFollowCritic', 'cost_weight'), 4.0, 24.0, 12.0),
    'path_align_w':   ((*_FP, 'PathAlignCritic', 'cost_weight'), 1.0, 12.0, 4.5),
    'prefer_fwd_w':   ((*_FP, 'PreferForwardCritic', 'cost_weight'), 1.0, 10.0, 3.5),
    'goal_w':         ((*_FP, 'GoalCritic', 'cost_weight'), 4.0, 20.0, 12.0),
    'temperature':    ((*_FP, 'temperature'), 0.08, 0.5, 0.3),
    'vx_std':         ((*_FP, 'vx_std'), 0.05, 0.2, 0.10),
    'wz_std':         ((*_FP, 'wz_std'), 0.2, 0.8, 0.45),
    'inflation_r':    ([('local_costmap', 'local_costmap', 'inflation_layer', 'inflation_radius'),
                        ('global_costmap', 'global_costmap', 'inflation_layer', 'inflation_radius')],
                       0.11, 0.28, 0.14),
    'cost_scaling':   ([('local_costmap', 'local_costmap', 'inflation_layer', 'cost_scaling_factor'),
                        ('global_costmap', 'global_costmap', 'inflation_layer', 'cost_scaling_factor')],
                       3.0, 20.0, 10.0),
    'pred_cost_far':  (('obstacle_predictor', 'cost_far'), 60.0, 220.0, 130.0),
    'dyn_safe_dist':  (('predictive_safety_filter', 'dyn_safe_dist'), 0.13, 0.26, 0.16),
    'stat_safe_dist': (('predictive_safety_filter', 'stat_safe_dist'), 0.125, 0.20, 0.14),
    'horizon_sec':    ('launch:horizon_sec', 1.0, 2.5, 2.0),
}


def _launch_bench_sim(domain: int, sc: dict, seed: int, extra: list, log_path: Path):
    import subprocess
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
               GAZEBO_MASTER_URI=f'http://localhost:{11345 + domain}')
    env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    cmd = (['ros2', 'launch', 'tb3_predictive_nav', 'week6_pred.launch.py', 'gui:=false', 'rviz:=false',
            f'seed:={seed}'] + [f'{k}:={v}' for k, v in sc.items()] + list(extra))
    return subprocess.Popen(cmd, env=env, stdout=log_path.open('w'), stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid)


def evaluate_bench(values: dict, trial_dir: Path, domain: int, seeds, goals: int) -> dict:
    """Run the goal evaluator for every (scenario, seed); raises if a sim does not come up."""
    import subprocess
    trial_dir.mkdir(parents=True, exist_ok=True)
    extra = write_params(values, trial_dir / 'params.yaml')
    rows = []
    for name, sc_all in BENCH_SCENARIOS.items():
        sc = {k: v for k, v in sc_all.items() if not k.startswith('_')}
        n_goals = int(sc_all.get('_goals', goals))
        goal_args = ['--goals', str(PKG_DIR / 'config' / sc_all['_goals_file'])] if '_goals_file' in sc_all else []
        for seed in seeds:
            tag = f'{name}_s{seed}'
            out_csv = trial_dir / f'{tag}.csv'
            log = trial_dir / f'{tag}_sim.log'
            sim = _launch_bench_sim(domain, sc, seed, extra, log)
            try:
                t0 = time.time()
                while log.read_text(errors='ignore').count('Managed nodes are active') < 2:
                    if time.time() - t0 > 180 or sim.poll() is not None:
                        raise RuntimeError(f'{tag}: sim stack not ready')
                    time.sleep(2)
                time.sleep(5)
                env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
                # wall-clock limit: 60 s sim timeout per goal, sim may run at ~1/3 real time on battery
                subprocess.run(['ros2', 'run', 'tb3_predictive_nav', 'goal_evaluator'] + goal_args +
                               ['--num-trials', str(n_goals), '--timeout', '60', '--out', str(out_csv),
                                '--ros-args', '-p', 'use_sim_time:=true'],
                               env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               timeout=n_goals * 200)
            finally:
                kill_sim(sim)
                time.sleep(3)
            got = list(csv.DictReader(out_csv.open())) if out_csv.exists() else []
            got = [r for r in got if r.get('nav2_status') != 'REJECTED']
            if len(got) < n_goals * 0.8:
                raise RuntimeError(f'{tag}: only {len(got)}/{n_goals} valid goals')
            rows += got
    n = len(rows)
    succ = [r for r in rows if r['success'] == 'True']
    coll = sum(r['collision'] == 'True' for r in rows)
    if SCORE_MODE == 'fast':
        # per goal: success 1 + up to 0.5 for speed (0.5 at <= 8 s, 0 at >= 40 s), collision -2, else 0
        per = [(1.0 + 0.5 * min(1.0, max(0.0, (40.0 - float(r['elapsed_sec'])) / 32.0)))
               if r['success'] == 'True' else (-2.0 if r['collision'] == 'True' else 0.0) for r in rows]
        score = float(np.mean(per))
    else:
        score = len(succ) / n - 2.0 * coll / n
    return dict(n=n, success=len(succ) / n, collision=coll / n, timeout=(n - len(succ) - coll) / n,
                mean_time=float(np.mean([float(r['elapsed_sec']) for r in succ])) if succ else float('nan'),
                score=score)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--study', default='tune_v1')
    ap.add_argument('--worker', type=int, default=0)
    ap.add_argument('--trials', type=int, default=20, help='trials for this worker')
    ap.add_argument('--episodes', type=int, default=30)
    ap.add_argument('--seed-offset', type=int, default=300_000)
    ap.add_argument('--validate', type=int, default=0,
                    help='instead of tuning: re-evaluate the default + the N best trials')
    ap.add_argument('--bench', action='store_true',
                    help='score with the goal evaluator in benchmark-style arenas (BENCH_SCENARIOS)')
    ap.add_argument('--goals', type=int, default=20, help='--bench: goals per (scenario, seed)')
    ap.add_argument('--bench-seeds', type=int, nargs='+', default=[1001],
                    help='--bench: obstacle seeds (tuning: 1001; held-out: e.g. 202 303 404 505)')
    ap.add_argument('--warm-start', default='',
                    help='study name whose top 4 trials are enqueued first (with the default)')
    ap.add_argument('--v3', action='store_true',
                    help='tune the real-robot config for speed in unknown environments (BENCH3, SPACE3)')
    args = ap.parse_args()
    if args.v3:
        global BASE_YAML, SPACE, BENCH_SCENARIOS, SCORE_MODE
        BASE_YAML = PKG_DIR / 'config' / 'nav2_mppi_pred_simreal.yaml'
        SPACE, BENCH_SCENARIOS, SCORE_MODE = SPACE3, BENCH3_SCENARIOS, 'fast'
        args.bench = True

    domain = 90 + args.worker
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)

    import optuna
    out_dir = PKG_DIR / 'results' / 'tune' / args.study
    out_dir.mkdir(parents=True, exist_ok=True)
    storage = optuna.storages.RDBStorage(f'sqlite:///{out_dir / "study.db"}',
                                         engine_kwargs={'connect_args': {'timeout': 60}})
    study = optuna.create_study(study_name=args.study, storage=storage, direction='maximize',
                                load_if_exists=True,
                                sampler=optuna.samplers.TPESampler(seed=args.worker, n_startup_trials=8,
                                                                   multivariate=True))
    if args.bench:
        def run_eval(vals, d):
            return evaluate_bench(vals, d, domain, args.bench_seeds, args.goals)
        vtag = 'bench_' + '_'.join(map(str, args.bench_seeds))
    else:
        seeds = list(range(args.seed_offset, args.seed_offset + args.episodes))

        def run_eval(vals, d):
            return evaluate(vals, d, domain, seeds)
        vtag = str(args.seed_offset)
    defaults = {k: v[3] for k, v in SPACE.items()}

    if args.validate:
        done = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        best = sorted(done, key=lambda t: t.value, reverse=True)[:args.validate]
        cands = [('default', defaults)] + [(f'trial{t.number}', t.params) for t in best]
        vfile = out_dir / f'validate_{vtag}.csv'
        new = not vfile.exists()
        if not new:  # skip candidates already validated on these seeds
            seen = {r['candidate'] for r in csv.DictReader(vfile.open())}
            cands = [c for c in cands if c[0] not in seen]
        with vfile.open('a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['candidate', 'n', 'success', 'collision', 'timeout', 'mean_time', 'score', 'params'])
            for name, vals in cands:
                s = run_eval(vals, out_dir / f'validate_{vtag}' / name)
                w.writerow([name, s['n'], s['success'], s['collision'], s['timeout'],
                            round(s['mean_time'], 1), round(s['score'], 3), vals])
                f.flush()
                print(f'[validate] {name:10s} success {s["success"]:.1%} collision {s["collision"]:.1%} '
                      f'timeout {s["timeout"]:.1%} t={s["mean_time"]:.1f}s score {s["score"]:.3f}', flush=True)
        return

    if args.worker == 0 and not study.trials:
        study.enqueue_trial(defaults)  # trial 0 = current configuration (reference)
        if args.warm_start:
            prev = optuna.load_study(study_name=args.warm_start, storage=f'sqlite:///{out_dir.parent / args.warm_start / "study.db"}')
            done = [t for t in prev.trials if t.state == optuna.trial.TrialState.COMPLETE]
            for t in sorted(done, key=lambda t: t.value, reverse=True)[:4]:
                study.enqueue_trial(t.params)

    def objective(trial):
        vals = {k: trial.suggest_float(k, lo, hi) for k, (_, lo, hi, _) in SPACE.items()}
        trial_dir = out_dir / f'trial_{trial.number:03d}'
        for attempt in range(2):
            try:
                s = run_eval(vals, trial_dir)
                break
            except Exception as exc:  # noqa: BLE001  - sim crash: retry once with a fresh sim
                print(f'[tune w{args.worker}] trial {trial.number} attempt {attempt}: {exc!r}', flush=True)
                time.sleep(5)
        else:
            raise RuntimeError('sim failed twice')
        for k in ('success', 'collision', 'timeout', 'mean_time'):
            trial.set_user_attr(k, s[k])
        print(f'[tune w{args.worker}] trial {trial.number:3d} score {s["score"]:+.3f} '
              f'succ {s["success"]:.2f} coll {s["collision"]:.2f} to {s["timeout"]:.2f} '
              f't={s["mean_time"]:.1f}s  {({k: round(v, 3) for k, v in vals.items()})}', flush=True)
        return s['score']

    study.optimize(objective, n_trials=args.trials, catch=(RuntimeError,))
    print(f'[tune w{args.worker}] best so far: trial {study.best_trial.number} '
          f'score {study.best_value:.3f} {study.best_params}', flush=True)


if __name__ == '__main__':
    main()
