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
    if path[0] == 'local_costmap':
        node = doc.setdefault('local_costmap', {}).setdefault('local_costmap', {})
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
        params, rest = _node_params(doc, path)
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


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--study', default='tune_v1')
    ap.add_argument('--worker', type=int, default=0)
    ap.add_argument('--trials', type=int, default=20, help='trials for this worker')
    ap.add_argument('--episodes', type=int, default=30)
    ap.add_argument('--seed-offset', type=int, default=300_000)
    ap.add_argument('--validate', type=int, default=0,
                    help='instead of tuning: re-evaluate the default + the N best trials')
    args = ap.parse_args()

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
    seeds = list(range(args.seed_offset, args.seed_offset + args.episodes))
    defaults = {k: v[3] for k, v in SPACE.items()}

    if args.validate:
        done = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        best = sorted(done, key=lambda t: t.value, reverse=True)[:args.validate]
        cands = [('default', defaults)] + [(f'trial{t.number}', t.params) for t in best]
        vfile = out_dir / f'validate_{args.seed_offset}.csv'
        new = not vfile.exists()
        with vfile.open('a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['candidate', 'n', 'success', 'collision', 'timeout', 'mean_time', 'score', 'params'])
            for name, vals in cands:
                s = evaluate(vals, out_dir / f'validate_{args.seed_offset}' / name, domain, seeds)
                w.writerow([name, s['n'], s['success'], s['collision'], s['timeout'],
                            round(s['mean_time'], 1), round(s['score'], 3), vals])
                f.flush()
                print(f'[validate] {name:10s} success {s["success"]:.1%} collision {s["collision"]:.1%} '
                      f'timeout {s["timeout"]:.1%} t={s["mean_time"]:.1f}s score {s["score"]:.3f}', flush=True)
        return

    if args.worker == 0 and not study.trials:
        study.enqueue_trial(defaults)  # trial 0 = current configuration (reference)

    def objective(trial):
        vals = {k: trial.suggest_float(k, lo, hi) for k, (_, lo, hi, _) in SPACE.items()}
        trial_dir = out_dir / f'trial_{trial.number:03d}'
        for attempt in range(2):
            try:
                s = evaluate(vals, trial_dir, domain, seeds)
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
