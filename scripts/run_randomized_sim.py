#!/usr/bin/env python3
"""Run reproducible one-episode randomized Gazebo navigation experiments.

Each episode starts a fresh simulation so the obstacle seed, count, speed range,
and motion mode are actually applied. Results and the episode manifest stay in
results/adaptation/<split>/ and never touch the frozen Week 7 data.
"""

import argparse
import csv
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path
import yaml

SCENARIOS = ('moving', 'both')
CONTROLLERS = ('mppi', 'mppi_pred')
FIELDS = ('episode', 'split', 'controller', 'scenario', 'obstacle_count',
          'mode', 'min_speed', 'max_speed', 'horizon_sec', 'prediction_mode', 'seed', 'goal_idx', 'target_x',
          'target_y', 'target_yaw', 'nav2_status', 'collision', 'success',
          'elapsed_sec', 'path_length_m', 'min_clearance_m')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--episodes', type=int, default=20)
    p.add_argument('--controllers', nargs='+', choices=CONTROLLERS, default=list(CONTROLLERS))
    p.add_argument('--scenarios', nargs='+', choices=SCENARIOS, default=list(SCENARIOS))
    p.add_argument('--split', choices=('tune', 'heldout'), default='tune')
    p.add_argument('--seed', type=int, default=7300, help='Seed for episode-manifest sampling')
    p.add_argument('--ros-domain-id', type=int, default=87,
                   help='Isolated ROS 2 domain for this experiment batch')
    p.add_argument('--horizon-sec', type=float, default=2.0,
                   help='Predicted-obstacle horizon for mppi_pred')
    p.add_argument('--prediction-mode', choices=('linear', 'reflect'), default='linear',
                   help='Forecast model used by mppi_pred')
    p.add_argument('--out-dir', default='')
    p.add_argument('--warmup-sec', type=float, default=18)
    p.add_argument('--timeout', type=float, default=60)
    p.add_argument('--post-trial-sec', type=float, default=2.0,
                   help='Keep simulator alive after goal completion to finish forecast-error scoring')
    a = p.parse_args()
    if a.episodes < 1:
        p.error('--episodes must be positive')
    if not 0 <= a.ros_domain_id <= 232:
        p.error('--ros-domain-id must be between 0 and 232')
    os.environ['ROS_DOMAIN_ID'] = str(a.ros_domain_id)

    root = Path(__file__).resolve().parent.parent
    out = Path(a.out_dir) if a.out_dir else root / 'results' / 'adaptation' / a.split
    out.mkdir(parents=True, exist_ok=True)
    manifest = out / 'episodes.csv'
    with (root / 'config' / 'week2_sim_goals.yaml').open(encoding='utf-8') as gf:
        goals = yaml.safe_load(gf)['goals']
    safe_goal_indices = [idx for idx, goal in enumerate(goals)
                         if math.hypot(float(goal['x']) + 1.10,
                                       float(goal['y']) + 1.10) >= 0.8]
    seen = set()
    if manifest.exists():
        with manifest.open(newline='', encoding='utf-8') as f:
            seen = {(int(r['episode']), r['controller']) for r in csv.DictReader(f)}
    new_file = not manifest.exists()
    rng = random.Random(a.seed + (1_000_000 if a.split == 'heldout' else 0))
    rows = []
    for i in range(1, a.episodes + 1):
        if all((i, ctrl) in seen for ctrl in a.controllers):
            continue
        scenario = rng.choice(a.scenarios)
        rows.append({'episode': i, 'split': a.split, 'scenario': scenario,
                     'count': 0 if scenario == 'fixed' else rng.randint(1, 5),
                     'mode': rng.choice(('patrol', 'bounce')),
                     'lo': round(rng.uniform(.05, .12), 3),
                     'hi': round(rng.uniform(.14, .20), 3),
                     'seed': rng.randint(1, 2**31 - 1),
                     'goal': rng.choice(safe_goal_indices)})
    if not rows:
        print('All requested episode IDs are already present in manifest; nothing to run.')
        return 0

    manifest_exists = manifest.exists()
    with manifest.open('a', newline='', encoding='utf-8') as mf:
        mw = csv.DictWriter(mf, fieldnames=FIELDS)
        if not manifest_exists:
            mw.writeheader()
        total = len(rows) * len(a.controllers)
        done = 0
        for ep in rows:
            for ctrl in a.controllers:
                if (ep['episode'], ctrl) in seen:
                    continue
                done += 1
                name = f"{a.split}_ep{ep['episode']:04d}_{ctrl}"
                result_csv = out / f'{name}_raw.csv'
                log_path = out / f'{name}.log'
                launch = ['ros2', 'launch', 'tb3_predictive_nav',
                          'week6_pred.launch.py' if ctrl == 'mppi_pred' else 'week3_sim.launch.py',
                          f"scenario:={ep['scenario']}", f"controller:={ctrl}",
                          f"num_obstacles:={ep['count']}", f"mode:={ep['mode']}",
                          f"min_speed:={ep['lo']}", f"max_speed:={ep['hi']}",
                          f"seed:={ep['seed']}", 'gui:=false', 'rviz:=false']
                if ctrl == 'mppi_pred':
                    launch.append(f'horizon_sec:={a.horizon_sec}')
                    launch.append(f'prediction_mode:={a.prediction_mode}')
                print(f"[{done}/{total}] ep={ep['episode']} {ctrl} {ep['scenario']} seed={ep['seed']}", flush=True)
                with log_path.open('w', encoding='utf-8') as log:
                    sim = subprocess.Popen(launch, stdout=log, stderr=subprocess.STDOUT,
                                           start_new_session=True)
                    try:
                        time.sleep(a.warmup_sec)
                        if sim.poll() is not None:
                            raise RuntimeError(f'Launch exited; see {log_path}')
                        goal_yaml = root / 'config' / 'week2_sim_goals.yaml'
                        episode_goals = out / f'{name}_goal.yaml'
                        with episode_goals.open('w', encoding='utf-8') as gf:
                            yaml.safe_dump({'goals': [goals[ep['goal']]]}, gf)
                        evaluator = subprocess.run([
                            'ros2', 'run', 'tb3_predictive_nav', 'goal_evaluator',
                            '--goals', str(episode_goals), '--num-trials', '1',
                            '--out', str(result_csv), '--timeout', str(a.timeout),
                            '--ros-args', '-p', 'use_sim_time:=true'], check=False)
                        if evaluator.returncode or not result_csv.exists():
                            raise RuntimeError(f'Evaluator failed; see {log_path}')
                        if a.post_trial_sec > 0:
                            time.sleep(a.post_trial_sec)
                    finally:
                        if sim.poll() is None:
                            try:
                                os.killpg(os.getpgid(sim.pid), signal.SIGINT)
                                sim.wait(timeout=7)
                            except (subprocess.TimeoutExpired, ProcessLookupError):
                                try:
                                    os.killpg(os.getpgid(sim.pid), signal.SIGKILL)
                                except ProcessLookupError:
                                    pass
                                sim.wait()
                with result_csv.open(newline='', encoding='utf-8') as rf:
                    result = next(csv.DictReader(rf))
                if result.get('nav2_status') == 'REJECTED':
                    raise RuntimeError(f'Nav2 rejected episode {ep["episode"]}; this is an infrastructure failure, not a scored trial. See {log_path}')
                record = {'episode': ep['episode'], 'split': a.split, 'controller': ctrl,
                          'scenario': ep['scenario'], 'obstacle_count': ep['count'],
                          'mode': ep['mode'], 'min_speed': ep['lo'], 'max_speed': ep['hi'],
                          'horizon_sec': a.horizon_sec if ctrl == 'mppi_pred' else '',
                          'prediction_mode': a.prediction_mode if ctrl == 'mppi_pred' else '',
                          'seed': ep['seed'], **result}
                mw.writerow({k: record.get(k, '') for k in FIELDS})
                mf.flush()
    print(f'Finished. Manifest: {manifest}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
