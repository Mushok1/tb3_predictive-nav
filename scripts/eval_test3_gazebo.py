#!/usr/bin/env python3
"""Headless Gazebo benchmark for test3 Option 4 trained PPO policy (Pure PPO vs PPO + VO Shield).

Runs completely from isolated /home/ayan/test3/install without touching ~/turtlebot3_ws.
"""

import csv
import os
from pathlib import Path
import signal
import subprocess
import time
from typing import List, Tuple

CASES: List[Tuple[str, List[str], int]] = [
    ('ppo_vo__S1_fixed', ['scenario:=fixed', 'num_obstacles:=0', 'seed:=101', 'use_vo_shield:=true'], 10),
    ('ppo_vo__S2_moving_patrol', ['scenario:=moving', 'num_obstacles:=3', 'mode:=patrol', 'seed:=202', 'use_vo_shield:=true'], 10),
    ('ppo_vo__S3_moving_dense', ['scenario:=moving', 'num_obstacles:=5', 'mode:=bounce', 'min_speed:=0.08', 'max_speed:=0.20', 'seed:=303', 'use_vo_shield:=true'], 10),
    ('ppo_vo__S4_fixed_and_moving', ['scenario:=both', 'num_obstacles:=3', 'mode:=patrol', 'seed:=404', 'use_vo_shield:=true'], 10),
    ('ppo_pure__S2_moving_patrol', ['scenario:=moving', 'num_obstacles:=3', 'mode:=patrol', 'seed:=202', 'use_vo_shield:=false'], 10),
]


def cleanup_gz() -> None:
    subprocess.run(['pkill', '-9', '-x', 'gzserver'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(['pkill', '-9', '-x', 'gzclient'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)


def run_case(label: str, args: List[str], trials: int, out_dir: Path) -> None:
    cleanup_gz()
    out_csv = out_dir / f'{label}.csv'
    log_path = out_dir / f'{label}_sim.log'

    env = os.environ.copy()
    env['TURTLEBOT3_MODEL'] = 'burger'
    env['ROS_DOMAIN_ID'] = '32'

    setup = 'source /opt/ros/humble/setup.bash && source /home/ayan/test3/install/setup.bash && '
    launch_cmd = (
        setup
        + 'ros2 launch tb3_predictive_nav test3_rl_sim.launch.py gui:=false rviz:=false '
        + ' '.join(args)
    )
    eval_cmd = (
        setup
        + f'ros2 run tb3_predictive_nav goal_evaluator --num-trials {trials} '
        + f'--timeout 60.0 --out {out_csv} --ros-args -p use_sim_time:=true'
    )

    print(f'\n==================== {label} ({trials} trials) ====================', flush=True)
    with log_path.open('w', encoding='utf-8') as lf:
        sim_proc = subprocess.Popen(
            ['bash', '-c', launch_cmd],
            env=env,
            stdout=lf,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    try:
        time.sleep(12.0)
        subprocess.run(['bash', '-c', eval_cmd], env=env, timeout=max(300, trials * 45))
    finally:
        try:
            os.killpg(os.getpgid(sim_proc.pid), signal.SIGINT)
            sim_proc.wait(timeout=6.0)
        except Exception:
            try:
                os.killpg(os.getpgid(sim_proc.pid), signal.SIGKILL)
            except Exception:
                pass
        cleanup_gz()


def summarize_dir(out_dir: Path) -> None:
    lines = [
        '# test3 Option 4 Gazebo Simulation Benchmark (PPO Policy)',
        '',
        '| Case | N | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |',
        '| :--- | ---: | ---: | ---: | ---: | ---: | ---: |',
    ]
    for label, _, _ in CASES:
        p = out_dir / f'{label}.csv'
        if not p.exists():
            continue
        with p.open('r', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        n = len(rows)
        if n == 0:
            continue
        succ = [r for r in rows if r['success'].strip().lower() == 'true']
        coll = [r for r in rows if r['collision'].strip().lower() == 'true']
        clrs = [float(r['min_clearance_m']) for r in rows if float(r['min_clearance_m']) > 0]
        mt = sum(float(r['elapsed_sec']) for r in succ) / len(succ) if succ else float('nan')
        mp = sum(float(r['path_length_m']) for r in succ) / len(succ) if succ else float('nan')
        mc = sum(clrs) / len(clrs) if clrs else float('nan')
        lines.append(
            f'| `{label}` | {n} | **{100.0*len(succ)/n:.1f}%** ({len(succ)}/{n}) | '
            f'{100.0*len(coll)/n:.1f}% ({len(coll)}) | {mt:.1f} | {mp:.2f} | {mc:.3f} |'
        )
    md = '\n'.join(lines) + '\n'
    (out_dir.parent / 'test3_gazebo_summary.md').write_text(md, encoding='utf-8')
    print('\n' + md, flush=True)


if __name__ == '__main__':
    out_dir = Path('/home/ayan/test3/results/gazebo_rl')
    out_dir.mkdir(parents=True, exist_ok=True)
    for label, args, trials in CASES:
        run_case(label, args, trials, out_dir)
    summarize_dir(out_dir)
