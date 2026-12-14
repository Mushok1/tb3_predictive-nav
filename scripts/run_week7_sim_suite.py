#!/usr/bin/env python3
"""Week 7 Overnight Simulation Suite: 3 controllers x 4 scenarios x 50 runs = 600 runs.

Resumable across multiple nights: skips any (controller, scenario) CSV that already
has >= runs_per_case completed trials. Runs Gazebo + Nav2 completely headless and
cleans up process groups cleanly between cells.

Examples:
  # Full 600-run suite (allow 2-3 nights; safe to Ctrl+C and resume next night)
  python3 scripts/run_week7_sim_suite.py --runs-per-case 50

  # Official Week 7 fallback (240 runs)
  python3 scripts/run_week7_sim_suite.py --runs-per-case 20

  # Quick 1-cell or smoke test
  python3 scripts/run_week7_sim_suite.py --runs-per-case 5 --controllers mppi mppi_pred --scenarios S2_moving_patrol
"""

import argparse
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List

SCENARIOS: Dict[str, Dict[str, str]] = {
    'S1_fixed': {
        'scenario': 'fixed',
        'num_obstacles': '0',
        'mode': 'patrol',
        'min_speed': '0.05',
        'max_speed': '0.20',
        'seed': '101',
    },
    'S2_moving_patrol': {
        'scenario': 'moving',
        'num_obstacles': '3',
        'mode': 'patrol',
        'min_speed': '0.05',
        'max_speed': '0.20',
        'seed': '202',
    },
    'S3_moving_dense': {
        'scenario': 'moving',
        'num_obstacles': '5',
        'mode': 'bounce',
        'min_speed': '0.08',
        'max_speed': '0.20',
        'seed': '303',
    },
    'S4_fixed_and_moving': {
        'scenario': 'both',
        'num_obstacles': '3',
        'mode': 'patrol',
        'min_speed': '0.05',
        'max_speed': '0.20',
        'seed': '404',
    },
}

ALL_CONTROLLERS = ['dwb', 'mppi', 'mppi_pred']
# mppi_pred + residual RL policy (opt-in: needs a trained model, see --rl-model)
EXTRA_CONTROLLERS = ['mppi_pred_rl']
RL_MODEL = ''


def count_valid_csv_rows(path: Path) -> int:
    """Count completed trials excluding infrastructure-startup REJECTED failures."""
    if not path.exists():
        return 0
    try:
        with path.open('r', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        if not rows:
            return 0
        non_rejected = [r for r in rows if r.get('nav2_status', '').strip() != 'REJECTED']
        return len(non_rejected)
    except Exception:
        return 0


def build_launch_cmd(controller: str, sc_cfg: Dict[str, str]) -> List[str]:
    if controller in ('mppi_pred', 'mppi_pred_rl'):
        residual = ([f'residual_mode:=policy', f'residual_model:={RL_MODEL}']
                    if controller == 'mppi_pred_rl' else [])
        return [
            'ros2', 'launch', 'tb3_predictive_nav', 'week6_pred.launch.py',
            f"scenario:={sc_cfg['scenario']}",
            f"num_obstacles:={sc_cfg['num_obstacles']}",
            f"mode:={sc_cfg['mode']}",
            f"min_speed:={sc_cfg['min_speed']}",
            f"max_speed:={sc_cfg['max_speed']}",
            f"seed:={sc_cfg['seed']}",
            'gui:=false',
            'rviz:=false',
        ] + residual
    return [
        'ros2', 'launch', 'tb3_predictive_nav', 'week3_sim.launch.py',
        f"controller:={controller}",
        f"scenario:={sc_cfg['scenario']}",
        f"num_obstacles:={sc_cfg['num_obstacles']}",
        f"mode:={sc_cfg['mode']}",
        f"min_speed:={sc_cfg['min_speed']}",
        f"max_speed:={sc_cfg['max_speed']}",
        f"seed:={sc_cfg['seed']}",
        'gui:=false',
        'rviz:=false',
    ]


def terminate_group(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return

    for sig, wait_s in [(signal.SIGINT, 6.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)]:
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                return
            time.sleep(0.2)


def cleanup_stray_gazebo() -> None:
    """Kill stray Gazebo processes on THIS suite's Gazebo port only.

    A blanket `pkill -9 gzserver` also killed other simulations on the machine (e.g. residual-RL
    training, which runs on its own GAZEBO_MASTER_URI port)."""
    my_uri = os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345').rstrip('/')
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/comm') as f:
                if f.read().strip() not in ('gzserver', 'gzclient'):
                    continue
            with open(f'/proc/{pid}/environ', 'rb') as f:
                env = dict(kv.split(b'=', 1) for kv in f.read().split(b'\0') if b'=' in kv)
        except OSError:
            continue
        uri = env.get(b'GAZEBO_MASTER_URI', b'http://localhost:11345').decode().rstrip('/')
        if uri == my_uri:
            try:
                os.kill(int(pid), signal.SIGKILL)
            except OSError:
                pass
    time.sleep(1.5)


def run_cell(
    controller: str,
    scenario_name: str,
    runs: int,
    out_csv: Path,
    log_dir: Path,
    warmup_sec: float,
    timeout_per_goal: float,
) -> bool:
    # Ensure no leftover Gazebo from a previous terminal blocks port 11345
    cleanup_stray_gazebo()
    sc_cfg = SCENARIOS[scenario_name]
    launch_cmd = build_launch_cmd(controller, sc_cfg)
    eval_cmd = [
        'ros2', 'run', 'tb3_predictive_nav', 'goal_evaluator',
        '--num-trials', str(runs),
        '--timeout', str(timeout_per_goal),
        '--out', str(out_csv),
        '--ros-args', '-p', 'use_sim_time:=true',
    ]

    log_dir.mkdir(parents=True, exist_ok=True)
    sim_log = (log_dir / f'{controller}__{scenario_name}_sim.log').open('w', encoding='utf-8')

    print(f'\n>>> [{controller} | {scenario_name}] Launching headless stack ({runs} runs)...', flush=True)
    sim_proc = subprocess.Popen(
        launch_cmd,
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )

    try:
        time.sleep(warmup_sec)
        if sim_proc.poll() is not None:
            print(f'!!! [{controller} | {scenario_name}] Sim stack exited early! Check {sim_log.name}', flush=True)
            return False

        print(f'>>> [{controller} | {scenario_name}] Running {runs} trials -> {out_csv.name}', flush=True)
        eval_res = subprocess.run(eval_cmd)
        done_rows = count_valid_csv_rows(out_csv)
        ok = (eval_res.returncode == 0) and (done_rows >= runs)
        print(f'<<< [{controller} | {scenario_name}] Completed {done_rows}/{runs} valid rows (ok={ok})', flush=True)
        return ok
    finally:
        terminate_group(sim_proc)
        sim_log.close()
        cleanup_stray_gazebo()


def main() -> None:
    parser = argparse.ArgumentParser(description='Run Week 7 simulation experiment matrix (resumable).')
    parser.add_argument('--runs-per-case', type=int, default=50,
                        help='Trials per (controller, scenario) cell (50 => 600 total; fallback 20 => 240)')
    parser.add_argument('--controllers', nargs='+', default=ALL_CONTROLLERS,
                        choices=ALL_CONTROLLERS + EXTRA_CONTROLLERS)
    parser.add_argument('--rl-model', default=str(Path(__file__).resolve().parent.parent / 'results'
                                                  / 'rl' / 'sac_v1' / 'final.zip'),
                        help='SAC model for controller mppi_pred_rl')
    parser.add_argument('--scenarios', nargs='+', default=list(SCENARIOS.keys()), choices=list(SCENARIOS.keys()))
    parser.add_argument('--out-dir', default='',
                        help='Output folder (default: results/week7_sim)')
    parser.add_argument('--warmup-sec', type=float, default=14.0,
                        help='Seconds to wait for headless Gazebo+Nav2 startup before trials')
    parser.add_argument('--timeout', type=float, default=60.0,
                        help='Per-goal timeout seconds')
    parser.add_argument('--force', action='store_true',
                        help='Re-run cells even if completed CSV already exists')
    args = parser.parse_args()
    global RL_MODEL
    RL_MODEL = args.rl_model
    if 'mppi_pred_rl' in args.controllers and not Path(RL_MODEL).is_file():
        parser.error(f'mppi_pred_rl needs a trained model: {RL_MODEL} not found (use --rl-model)')

    repo_root = Path(__file__).resolve().parent.parent
    out_dir = Path(args.out_dir) if args.out_dir else (repo_root / 'results' / 'week7_sim')
    log_dir = out_dir / 'logs'
    out_dir.mkdir(parents=True, exist_ok=True)

    total_cells = len(args.controllers) * len(args.scenarios)
    print(
        f'Week 7 Suite: {len(args.controllers)} controllers x {len(args.scenarios)} scenarios '
        f'x {args.runs_per_case} runs = {total_cells * args.runs_per_case} total runs'
    )
    print(f'Output directory: {out_dir}')

    completed = 0
    try:
        for sc in args.scenarios:
            for ctrl in args.controllers:
                csv_path = out_dir / f'{ctrl}__{sc}.csv'
                existing = count_valid_csv_rows(csv_path)
                if (not args.force) and existing >= args.runs_per_case:
                    print(f'[SKIP] {ctrl} | {sc} already has {existing}/{args.runs_per_case} valid rows.')
                    completed += 1
                    continue

                ok = run_cell(
                    controller=ctrl,
                    scenario_name=sc,
                    runs=args.runs_per_case,
                    out_csv=csv_path,
                    log_dir=log_dir,
                    warmup_sec=args.warmup_sec,
                    timeout_per_goal=args.timeout,
                )
                if not ok:
                    print(f'[RETRY] Retrying {ctrl} | {sc} once after cleanup...', flush=True)
                    ok = run_cell(
                        controller=ctrl,
                        scenario_name=sc,
                        runs=args.runs_per_case,
                        out_csv=csv_path,
                        log_dir=log_dir,
                        warmup_sec=args.warmup_sec + 4.0,
                        timeout_per_goal=args.timeout,
                    )
                if ok:
                    completed += 1
    except KeyboardInterrupt:
        print('\nInterrupted by user — partial progress is saved and resumable!', flush=True)
        cleanup_stray_gazebo()
        sys.exit(130)

    print(f'\nFinished {completed}/{total_cells} cells.')
    print('Generate summary table & plots with:')
    print(f'  python3 {repo_root / "scripts" / "analyze_results.py"} --sim-dir {out_dir}')


if __name__ == '__main__':
    main()
