#!/usr/bin/env python3
"""Automated headless parameter tuner for the 10x10 m static maze (Optuna + SQLite).

Optimizes Nav2 MPPI, local/global costmaps, velocity smoother, and static safety filter for:
  1. Zero collisions (hard safety priority; min LiDAR clearance >= collision_dist = 0.125 m)
  2. Maximum effective speed through tight 0.74-0.88 m corridors
  3. Minimal narrow-wall hesitation, reversing, and corridor wiggling

Trial 0 is always the current config/nav2_mppi_maze_10x10.yaml baseline.
Resumable anytime via SQLite (results/tune/<study>/study.db).

Examples:
  # Run for a fixed wall-clock duration (recommended for overnight runs)
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --hours 4

  # Run for a fixed number of trials
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --trials 25

  # Run until whichever finishes first (6 hours OR 50 trials)
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --hours 6 --trials 50

  # Run continuously until Ctrl+C
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --hours 0 --trials 0

  # Validate baseline + top 3 trials on unseen corridors (goals_maze_10x10_val.yaml)
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --validate 3

  # Print summary table & export best_params.yaml without running Gazebo
  python3 scripts/tune_maze_10x10.py --study maze10_fast_v1 --summary
"""

import argparse
import copy
import csv
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

PKG_DIR = Path(__file__).resolve().parent.parent
BASE_YAML = PKG_DIR / 'config' / 'nav2_mppi_maze_10x10.yaml'
DEFAULT_TUNE_GOALS = PKG_DIR / 'config' / 'goals_maze_10x10_tune.yaml'
DEFAULT_VAL_GOALS = PKG_DIR / 'config' / 'goals_maze_10x10_val.yaml'
EVALUATOR_SCRIPT = PKG_DIR / 'scripts' / 'maze_goal_evaluator.py'


def build_space(max_vx: float = 0.22) -> Dict[str, Tuple]:
    """Return parameter search space: name -> (kind, low, high, default[, step])."""
    vx_hi = max(0.22, float(max_vx))
    return {
        # Kinematics (synced across MPPI, velocity_smoother, and predictive_safety_filter)
        'vx_max':             ('float', 0.19,  vx_hi, 0.22),
        'wz_max':             ('float', 1.80,  2.84,  2.20),
        # MPPI sampling & lookahead
        'temperature':        ('float', 0.10,  0.45,  0.30),
        'wz_std':             ('float', 0.70,  1.65,  1.00),
        'time_steps':         ('int',   28,    56,    48,    2),
        'prune_distance':     ('float', 0.65,  1.35,  0.85),
        # MPPI critics (balance decisive forward speed vs wall clearance & crisp goal arrival)
        'cost_critic_w':      ('float', 0.25,  3.00,  1.50),
        'goal_critic_w':      ('float', 3.00,  14.00, 12.00),
        'goal_angle_w':       ('float', 2.00,  12.00, 4.00),
        'path_follow_w':      ('float', 8.00,  26.00, 12.00),
        'path_align_w':       ('float', 2.00,  14.00, 6.00),
        'path_angle_w':       ('float', 1.50,  10.00, 6.00),
        'prefer_fwd_w':       ('float', 1.50,  10.00, 1.50),
        # Tight-but-safe costmap footprint & inflation
        'robot_radius':       ('float', 0.108, 0.128, 0.125),
        'local_inflation_r':  ('float', 0.130, 0.230, 0.190),
        'local_cost_scaling': ('float', 8.00,  28.00, 11.00),
        'global_inflation_r': ('float', 0.200, 0.360, 0.340),
        # Static safety filter margins (tightest safe margin without hesitation)
        'stat_safe_dist':     ('float', 0.112, 0.155, 0.135),
        'static_horizon_sec': ('float', 0.150, 0.450, 0.350),
    }


def apply_params_to_doc(base_doc: dict, values: Dict[str, float]) -> dict:
    """Apply sampled parameters consistently across all coupled Nav2 & safety-filter sections."""
    doc = copy.deepcopy(base_doc)

    vx_max = round(float(values['vx_max']), 4)
    wz_max = round(float(values['wz_max']), 4)
    robot_r = round(float(values['robot_radius']), 4)
    stat_safe = round(float(values['stat_safe_dist']), 4)
    stat_hard = round(max(0.102, stat_safe - 0.020), 4)

    # 1. MPPI Controller
    fp = doc['controller_server']['ros__parameters']['FollowPath']
    fp['vx_max'] = vx_max
    fp['wz_max'] = wz_max
    fp['temperature'] = round(float(values['temperature']), 4)
    fp['wz_std'] = round(float(values['wz_std']), 4)
    fp['time_steps'] = int(round(values['time_steps']))
    fp['prune_distance'] = round(float(values['prune_distance']), 4)
    fp['CostCritic']['cost_weight'] = round(float(values['cost_critic_w']), 4)
    if 'goal_critic_w' in values:
        fp['GoalCritic']['cost_weight'] = round(float(values['goal_critic_w']), 4)
    if 'goal_angle_w' in values:
        fp['GoalAngleCritic']['cost_weight'] = round(float(values['goal_angle_w']), 4)
    fp['PathFollowCritic']['cost_weight'] = round(float(values['path_follow_w']), 4)
    fp['PathAlignCritic']['cost_weight'] = round(float(values['path_align_w']), 4)
    fp['PathAngleCritic']['cost_weight'] = round(float(values['path_angle_w']), 4)
    fp['PreferForwardCritic']['cost_weight'] = round(float(values['prefer_fwd_w']), 4)

    # 2. Local & Global Costmaps
    lc = doc['local_costmap']['local_costmap']['ros__parameters']
    lc['robot_radius'] = robot_r
    lc['inflation_layer']['inflation_radius'] = round(float(values['local_inflation_r']), 4)
    lc['inflation_layer']['cost_scaling_factor'] = round(float(values['local_cost_scaling']), 4)

    gc = doc['global_costmap']['global_costmap']['ros__parameters']
    gc['robot_radius'] = robot_r
    gc['inflation_layer']['inflation_radius'] = round(float(values['global_inflation_r']), 4)

    # 3. Velocity Smoother (must not bottleneck tuned vx_max / wz_max)
    vs = doc['velocity_smoother']['ros__parameters']
    vs['max_velocity'] = [vx_max, 0.0, wz_max]
    vs['min_velocity'] = [float(vs['min_velocity'][0]), 0.0, -wz_max]

    # 4. Predictive Safety Filter (must match kinematics & tighten static hesitation margin)
    sf = doc.setdefault('predictive_safety_filter', {}).setdefault('ros__parameters', {})
    sf['max_vel_x'] = vx_max
    sf['max_vel_theta'] = wz_max
    sf['stat_safe_dist'] = stat_safe
    sf['stat_hard_dist'] = stat_hard
    sf['static_horizon_sec'] = round(float(values['static_horizon_sec']), 4)

    return doc


def write_params_yaml(values: Dict[str, float], out_path: Path) -> None:
    import yaml
    base_doc = yaml.safe_load(BASE_YAML.read_text(encoding='utf-8'))
    doc = apply_params_to_doc(base_doc, values)
    out_path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding='utf-8')


def compute_score(rows: List[dict], vx_ref: float = 0.22) -> dict:
    """Compute multi-aspect maze performance summary & scalar score.

    Prioritizes:
      1. Zero collisions & 100% goal completion (collision penalty = -3.5 * collision_rate)
      2. High effective speed along shortest corridor path (effective_speed_mps / vx_ref)
      3. Low narrow-corridor hesitation & reversing (hesitation_ratio, reverse_ratio)
      4. Low wall-to-wall oscillation (angular_jitter)
    """
    n = len(rows)
    if n == 0:
        raise ValueError('No goal rows to score')

    succ = [r for r in rows if str(r.get('success')).strip().lower() == 'true']
    coll = [r for r in rows if str(r.get('collision')).strip().lower() == 'true']
    timeouts = [r for r in rows if str(r.get('nav2_status', '')).strip() == 'TIMEOUT']

    success_rate = len(succ) / n
    collision_rate = len(coll) / n
    timeout_rate = len(timeouts) / n

    if succ:
        total_sp = sum(float(r['shortest_path_m']) for r in succ)
        total_t = sum(float(r['elapsed_sec']) for r in succ)
        eff_speed = total_sp / total_t if total_t > 0.1 else 0.0
        mean_hes = sum(float(r['hesitation_ratio']) for r in succ) / len(succ)
        mean_rev = sum(float(r['reverse_ratio']) for r in succ) / len(succ)
        mean_jit = sum(float(r['angular_jitter']) for r in succ) / len(succ)
        clrs = [float(r['min_clearance_m']) for r in succ if float(r['min_clearance_m']) > 0.0]
        min_clr = min(clrs) if clrs else -1.0
    else:
        total_t = 0.0
        eff_speed = 0.0
        mean_hes = 1.0
        mean_rev = 0.0
        mean_jit = 0.0
        min_clr = -1.0

    speed_norm = eff_speed / max(vx_ref, 0.10)
    base = success_rate - 3.5 * collision_rate
    perf = success_rate * (
        0.90 * speed_norm
        - 0.50 * mean_hes
        - 0.35 * mean_rev
        - 0.08 * min(mean_jit, 2.0)
    )
    score = base + perf

    return {
        'n': n,
        'success': round(success_rate, 4),
        'collision': round(collision_rate, 4),
        'timeout': round(timeout_rate, 4),
        'total_time_s': round(total_t, 1),
        'eff_speed_mps': round(eff_speed, 4),
        'hesitation': round(mean_hes, 4),
        'reverse': round(mean_rev, 4),
        'jitter': round(mean_jit, 4),
        'min_clearance_m': round(min_clr, 3),
        'score': round(score, 4),
    }


def _sim_env(domain: int) -> dict:
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain)
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['GAZEBO_MASTER_URI'] = f'http://localhost:{11345 + domain}'
    env['TURTLEBOT3_MODEL'] = env.get('TURTLEBOT3_MODEL', 'burger')
    env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    if not os.path.exists('/dev/nvidia0'):
        env.pop('__NV_PRIME_RENDER_OFFLOAD', None)
        env.pop('__GLX_VENDOR_LIBRARY_NAME', None)
    return env


def _kill_process_group(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGINT)
        proc.wait(timeout=18)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:  # noqa: BLE001
            pass


def _cleanup_stray_gazebo(single_worker: bool) -> None:
    if single_worker:
        for proc_name in ('gzserver', 'gzclient'):
            try:
                subprocess.run(['pkill', '-9', '-x', proc_name],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                pass
    if shutil.which('fastdds'):
        try:
            # /opt/ros/humble/bin/fastdds lacks a shebang on some Ubuntu installs, so invoke via bash
            subprocess.run(['bash', '-c', 'fastdds shm clean'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
        except (OSError, subprocess.SubprocessError):
            pass


def evaluate_maze(
    values: Dict[str, float],
    trial_dir: Path,
    domain: int,
    goals_yaml: Path,
    collision_dist: float,
    max_collisions: int,
    vx_ref: float,
    single_worker: bool,
) -> dict:
    """Launch headless 10x10 maze sim, run all legs, clean up, and return summary metrics."""
    trial_dir.mkdir(parents=True, exist_ok=True)
    params_path = trial_dir / 'params.yaml'
    out_csv = trial_dir / 'legs.csv'
    sim_log = trial_dir / 'sim.log'
    eval_log = trial_dir / 'eval.log'

    write_params_yaml(values, params_path)
    _cleanup_stray_gazebo(single_worker)
    time.sleep(1.0)

    env = _sim_env(domain)
    launch_cmd = [
        'ros2', 'launch', 'tb3_predictive_nav', 'week6_pred.launch.py',
        'scenario:=maze_10x10',
        'num_obstacles:=0',
        'gui:=false',
        'rviz:=false',
        f'params_file:={params_path}',
    ]

    sim_proc = None
    with sim_log.open('w', encoding='utf-8') as sim_f:
        sim_proc = subprocess.Popen(
            launch_cmd,
            env=env,
            stdout=sim_f,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
        )
        try:
            t0 = time.monotonic()
            while True:
                text = sim_log.read_text(encoding='utf-8', errors='ignore')
                if text.count('Managed nodes are active') >= 2:
                    break
                if sim_proc.poll() is not None:
                    raise RuntimeError(f'sim exited early (rc={sim_proc.returncode}); check {sim_log}')
                if time.monotonic() - t0 > 180.0:
                    raise RuntimeError(f'sim stack not ready within 180 s; check {sim_log}')
                time.sleep(2.0)

            # Give Gazebo + AMCL + safety filter a few seconds to settle before Leg 1
            time.sleep(5.0)

            eval_cmd = [
                sys.executable, str(EVALUATOR_SCRIPT),
                '--goals', str(goals_yaml),
                '--out', str(out_csv),
                '--collision-dist', str(collision_dist),
                '--max-collisions', str(max_collisions),
                '--ros-args', '-p', 'use_sim_time:=true',
            ]
            with eval_log.open('w', encoding='utf-8') as eval_f:
                subprocess.run(
                    eval_cmd,
                    env=env,
                    stdout=eval_f,
                    stderr=subprocess.STDOUT,
                    timeout=2400,
                    check=False,
                )
        finally:
            _kill_process_group(sim_proc)
            time.sleep(2.0)
            _cleanup_stray_gazebo(single_worker)

    if not out_csv.exists():
        raise RuntimeError(f'evaluator produced no CSV; check {eval_log}')

    with out_csv.open('r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))

    rejected = sum(1 for r in rows if r.get('nav2_status') == 'REJECTED')
    if not rows or rejected > len(rows) * 0.25:
        raise RuntimeError(f'invalid eval run ({len(rows)} rows, {rejected} REJECTED); check {eval_log}')

    return compute_score(rows, vx_ref=vx_ref)


def print_summary(study, out_dir: Path, top_k: int = 10) -> None:
    import optuna
    done = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    if not done:
        print('No completed trials yet.')
        return

    ranked = sorted(done, key=lambda t: t.value, reverse=True)
    print(f'\n=== Study: {study.study_name} ({len(done)} completed trials) ===')
    print(f'{"Rank":>4s} {"Trial":>5s} {"Score":>7s} {"Succ":>6s} {"Coll":>6s} '
          f'{"EffV":>7s} {"Hes":>6s} {"Rev":>6s} {"MinClr":>7s} {"Time":>6s}')
    for rank, t in enumerate(ranked[:top_k], 1):
        a = t.user_attrs
        tag = '*' if t.number == 0 else ' '
        print(
            f'{rank:4d} {t.number:4d}{tag} {t.value:+7.3f} '
            f'{a.get("success", 0.0)*100:5.1f}% {a.get("collision", 0.0)*100:5.1f}% '
            f'{a.get("eff_speed_mps", 0.0):6.3f}  {a.get("hesitation", 0.0)*100:5.1f}% '
            f'{a.get("reverse", 0.0)*100:5.1f}% {a.get("min_clearance_m", -1.0):6.3f}m '
            f'{a.get("total_time_s", 0.0):5.1f}s'
        )
    print('  (* = Trial 0 baseline)')

    best = ranked[0]
    best_yaml = out_dir / 'best_params.yaml'
    write_params_yaml(best.params, best_yaml)
    print(f'\nExported best config (trial {best.number}, score {best.value:+.4f}) -> {best_yaml}')


def main() -> None:
    ap = argparse.ArgumentParser(description='Automated Optuna tuner for static 10x10 maze.')
    ap.add_argument('--study', default='maze10_fast_v1', help='Optuna study name (resumable)')
    ap.add_argument('--hours', type=float, default=0.0,
                    help='Wall-clock time limit in hours (0 = no time limit)')
    ap.add_argument('--trials', type=int, default=0,
                    help='Maximum number of new trials to run (0 = no trial cap; both 0 = run until Ctrl+C)')
    ap.add_argument('--max-vx', type=float, default=0.22,
                    help='Upper bound for vx_max in m/s (default 0.22 = real Burger hardware limit)')
    ap.add_argument('--collision-dist', type=float, default=0.125,
                    help='LiDAR collision threshold in meters (default: 0.125)')
    ap.add_argument('--max-collisions', type=int, default=2,
                    help='Early-abort tuning trial after N collisions (0 = disable)')
    ap.add_argument('--goals', default=str(DEFAULT_TUNE_GOALS), help='Tuning goals YAML')
    ap.add_argument('--val-goals', default=str(DEFAULT_VAL_GOALS), help='Held-out validation goals YAML')
    ap.add_argument('--validate', type=int, default=0,
                    help='Instead of tuning: validate baseline + top N trials on --val-goals')
    ap.add_argument('--summary', action='store_true',
                    help='Print top trials table and export best_params.yaml without launching sim')
    ap.add_argument('--domain', type=int, default=91, help='Isolated ROS_DOMAIN_ID (default: 91)')
    ap.add_argument('--worker', type=int, default=0, help='Worker index (use 0 on 4 GB VM)')
    ap.add_argument('--keep-other-gz', action='store_true',
                    help='Do not pkill stray gzserver processes (set if running multiple workers)')
    args = ap.parse_args()

    try:
        import optuna
    except ImportError:
        print('ERROR: optuna is not installed in this Python environment.', file=sys.stderr)
        print('Install it with:  python3 -m pip install --user optuna', file=sys.stderr)
        sys.exit(2)

    space = build_space(max_vx=args.max_vx)
    defaults = {k: v[3] for k, v in space.items()}

    out_dir = PKG_DIR / 'results' / 'tune' / args.study
    out_dir.mkdir(parents=True, exist_ok=True)
    storage = optuna.storages.RDBStorage(
        f'sqlite:///{out_dir / "study.db"}',
        engine_kwargs={'connect_args': {'timeout': 60}},
    )
    study = optuna.create_study(
        study_name=args.study,
        storage=storage,
        direction='maximize',
        load_if_exists=True,
        sampler=optuna.samplers.TPESampler(
            seed=42 + args.worker,
            n_startup_trials=10,
            multivariate=True,
        ),
    )

    if args.summary:
        print_summary(study, out_dir)
        return

    single_worker = not args.keep_other_gz

    if args.validate > 0:
        done = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        if not done:
            print('No completed trials found to validate.')
            return
        best = sorted(done, key=lambda t: t.value, reverse=True)[:args.validate]
        cands = [('baseline', defaults)] + [(f'trial_{t.number:03d}', t.params) for t in best]
        val_csv = out_dir / 'validate_unseen.csv'
        new_file = not val_csv.exists()
        with val_csv.open('a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if new_file:
                w.writerow([
                    'candidate', 'n', 'success', 'collision', 'timeout',
                    'total_time_s', 'eff_speed_mps', 'hesitation', 'reverse',
                    'jitter', 'min_clearance_m', 'score', 'params',
                ])
            for name, vals in cands:
                print(f'[validate] Running {name} on {Path(args.val_goals).name}...', flush=True)
                s = evaluate_maze(
                    values=vals,
                    trial_dir=out_dir / 'validate_unseen' / name,
                    domain=args.domain + args.worker,
                    goals_yaml=Path(args.val_goals),
                    collision_dist=args.collision_dist,
                    max_collisions=0,
                    vx_ref=args.max_vx,
                    single_worker=single_worker,
                )
                w.writerow([
                    name, s['n'], s['success'], s['collision'], s['timeout'],
                    s['total_time_s'], s['eff_speed_mps'], s['hesitation'], s['reverse'],
                    s['jitter'], s['min_clearance_m'], s['score'], vals,
                ])
                f.flush()
                print(
                    f'[validate] {name:10s} score={s["score"]:+.3f} succ={s["success"]*100:5.1f}% '
                    f'coll={s["collision"]*100:4.1f}% eff_v={s["eff_speed_mps"]:.3f}m/s '
                    f'hes={s["hesitation"]*100:4.1f}% clr={s["min_clearance_m"]:.3f}m t={s["total_time_s"]:.1f}s',
                    flush=True,
                )
        return

    # Trial 0 is always the untouched baseline configuration
    if args.worker == 0 and not study.trials:
        study.enqueue_trial(defaults)

    # Interpret stopping criteria cleanly:
    #   --hours H --trials N -> stop when either H hours OR N trials is reached
    #   --hours H            -> stop after H hours (unlimited trials)
    #   --trials N           -> stop after N trials (no time limit)
    #   neither set          -> run indefinitely until Ctrl+C
    timeout_sec = args.hours * 3600.0 if args.hours > 0 else None
    n_trials = args.trials if args.trials > 0 else None

    mode_desc = []
    if n_trials is not None:
        mode_desc.append(f'max {n_trials} trials')
    if timeout_sec is not None:
        mode_desc.append(f'max {args.hours:.2f} hours')
    if not mode_desc:
        mode_desc.append('continuous until Ctrl+C')

    print(
        f'[maze_tune] study={args.study} | stop: {" OR ".join(mode_desc)} | '
        f'goals={Path(args.goals).name} | max_vx={args.max_vx:.2f} m/s | '
        f'collision_dist={args.collision_dist:.3f} m',
        flush=True,
    )

    best_score_so_far = max(
        (t.value for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE),
        default=-1e9,
    )

    def objective(trial) -> float:
        nonlocal best_score_so_far
        vals: Dict[str, float] = {}
        for name, spec in space.items():
            kind = spec[0]
            if kind == 'int':
                vals[name] = trial.suggest_int(name, spec[1], spec[2], step=spec[4])
            else:
                vals[name] = trial.suggest_float(name, spec[1], spec[2])

        trial_dir = out_dir / f'trial_{trial.number:03d}'
        last_exc = None
        for attempt in range(2):
            try:
                s = evaluate_maze(
                    values=vals,
                    trial_dir=trial_dir,
                    domain=args.domain + args.worker,
                    goals_yaml=Path(args.goals),
                    collision_dist=args.collision_dist,
                    max_collisions=args.max_collisions,
                    vx_ref=args.max_vx,
                    single_worker=single_worker,
                )
                break
            except Exception as exc:  # noqa: BLE001
                last_exc = exc
                print(f'[maze_tune] trial {trial.number:3d} attempt {attempt + 1} failed: {exc}', flush=True)
                time.sleep(5.0)
        else:
            raise RuntimeError(f'trial {trial.number} sim failed twice: {last_exc}')

        for k in ('n', 'success', 'collision', 'timeout', 'total_time_s',
                  'eff_speed_mps', 'hesitation', 'reverse', 'jitter', 'min_clearance_m'):
            trial.set_user_attr(k, s[k])

        star = ''
        if s['score'] > best_score_so_far:
            best_score_so_far = s['score']
            write_params_yaml(vals, out_dir / 'best_params.yaml')
            star = '  <-- NEW BEST'

        print(
            f'[maze_tune] trial {trial.number:3d} score={s["score"]:+.3f} '
            f'succ={s["success"]*100:5.1f}% coll={s["collision"]*100:4.1f}% '
            f'eff_v={s["eff_speed_mps"]:.3f}m/s hes={s["hesitation"]*100:4.1f}% '
            f'rev={s["reverse"]*100:4.1f}% clr={s["min_clearance_m"]:.3f}m '
            f't={s["total_time_s"]:.1f}s{star}',
            flush=True,
        )
        return s['score']

    try:
        study.optimize(
            objective,
            n_trials=n_trials,
            timeout=timeout_sec,
            catch=(RuntimeError,),
        )
    except KeyboardInterrupt:
        print('\n[maze_tune] Interrupted cleanly by user; all completed trials are saved.', flush=True)

    print_summary(study, out_dir)


if __name__ == '__main__':
    main()
