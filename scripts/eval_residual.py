#!/usr/bin/env python3
"""Paired evaluation: residual policy vs plain MPPI + prediction on identical random episodes.

For every episode seed the same start, goal and obstacle layout is run twice:
  baseline : zero residual (exactly MPPI + prediction + safety filter)
  policy   : trained SAC residual (deterministic)
Seeds start at --seed-offset (default 100000), away from the training seeds.

  python3 scripts/eval_residual.py --model results/rl/sac_v1/final.zip --episodes 50

Writes results/rl/<run>/eval_<tag>.csv and prints success / collision / timeout rates.
"""

import argparse
import csv
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from train_residual import kill_sim, launch_sim  # noqa: E402


def run_episode(env, seed: int, model=None):
    obs, info = env.reset(seed=seed)
    ret, n = 0.0, 0
    while True:
        if model is None:
            act = np.zeros(2, dtype=np.float32)
        else:
            act, _ = model.predict(obs, deterministic=True)
        obs, r, term, trunc, info = env.step(act)
        ret += r
        n += 1
        if term or trunc:
            return dict(info, ret=round(ret, 2), steps=n)


def summarize(rows, label):
    n = len(rows)
    if n == 0:
        return
    out = [r['outcome'] for r in rows]
    succ = [r for r in rows if r['outcome'] == 'success']
    print(f'{label:9s} n={n:3d}  success {out.count("success") / n:6.1%}  '
          f'collision {out.count("collision") / n:6.1%}  timeout {out.count("timeout") / n:6.1%}  '
          f'aborted {out.count("aborted") / n:6.1%}  '
          f'mean time (succ) {np.mean([r["elapsed"] for r in succ]) if succ else float("nan"):5.1f} s  '
          f'mean min clr {np.mean([r["min_clearance"] for r in rows if np.isfinite(r["min_clearance"])]):.3f} m')


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True)
    ap.add_argument('--episodes', type=int, default=50)
    ap.add_argument('--seed-offset', type=int, default=100_000)
    ap.add_argument('--domain', type=int, default=89)
    ap.add_argument('--tag', default='')
    ap.add_argument('--baseline-only', action='store_true',
                    help='only run the zero-residual baseline (environment sanity check)')
    args = ap.parse_args()

    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    from stable_baselines3 import SAC

    from tb3_predictive_nav.residual_env import ResidualNavEnv

    model_path = Path(args.model).resolve()
    run_dir = model_path.parent if model_path.parent.name != 'checkpoints' else model_path.parent.parent
    out_csv = run_dir / f'eval_{args.tag or model_path.stem}.csv'
    model = None if args.baseline_only else SAC.load(model_path, device='cpu')
    if args.baseline_only:
        out_csv = run_dir / f'eval_baseline_{args.tag or "env"}.csv'

    sim = launch_sim(args.domain, run_dir / 'eval_sim.log')
    rows = {'baseline': [], 'policy': []}
    try:
        env = ResidualNavEnv(seed=args.seed_offset)
        if not env.wait_until_ready(timeout=180.0):
            raise RuntimeError('sim stack not ready')
        with out_csv.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seed', 'variant', 'outcome', 'elapsed', 'min_clearance', 'return', 'steps',
                        'obstacles', 'mode', 'max_speed', 'start', 'goal'])
            for i in range(args.episodes):
                seed = args.seed_offset + i
                variants = (('baseline', None),) if args.baseline_only else \
                    (('baseline', None), ('policy', model))
                for variant, m in variants:
                    r = run_episode(env, seed, m)
                    rows[variant].append(r)
                    w.writerow([seed, variant, r['outcome'], r['elapsed'], r['min_clearance'],
                                r['ret'], r['steps'], r['obstacles'], r['mode'], r['max_speed'],
                                '%.2f %.2f' % tuple(r['start']), '%.2f %.2f' % tuple(r['goal'])])
                    f.flush()
                print(f'[{i + 1}/{args.episodes}] seed {seed}: baseline={rows["baseline"][-1]["outcome"]:9s} '
                      f'policy={rows["policy"][-1]["outcome"] if rows["policy"] else "-"}', flush=True)
        env.close()
    finally:
        kill_sim(sim)

    print(f'\n=== {model_path.name}: {args.episodes} paired episodes -> {out_csv}')
    summarize(rows['baseline'], 'baseline')
    summarize(rows['policy'], 'policy')


if __name__ == '__main__':
    t0 = time.time()
    main()
    print(f'wall time {(time.time() - t0) / 60:.1f} min')
