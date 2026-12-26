#!/usr/bin/env python3
"""Continuous Optuna TPE tuner for fast, zero-scrape navigation through 35-40 cm tight corridors
and sharp 90-deg corridor entries.

Runs headless Gazebo trials continuously until Ctrl+C (or --trials / --hours).
On every new best trial, automatically exports BOTH:
  - results/tune/<study>/best_params.yaml       (simulation YAML)
  - results/tune/<study>/best_real_params.yaml  (real TurtleBot3 YAML, use_sim_time: False)
"""

import argparse
import copy
import csv
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

PKG_DIR = Path(__file__).resolve().parent.parent
SIM_BASE_YAML = PKG_DIR / 'config' / 'nav2_mppi_tight_35cm.yaml'
REAL_BASE_YAML = PKG_DIR / 'config' / 'nav2_mppi_maze_real.yaml'
DEFAULT_GOALS = PKG_DIR / 'config' / 'goals_tight_35cm.yaml'
EVALUATOR_SCRIPT = PKG_DIR / 'scripts' / 'tight_corridor_evaluator.py'


def build_space(max_vx: float = 0.22) -> Dict[str, Tuple]:
    """21 coupled params targeting fast 35-40 cm corridor traversal & crisp 90-deg entries."""
    vx_hi = max(0.22, float(max_vx))
    return {
        # Kinematics (synced across MPPI, velocity_smoother, predictive_safety_filter)
        'vx_max':                ('float', 0.19,  vx_hi, 0.20),
        'wz_max':                ('float', 1.60,  2.84,  1.80),
        # MPPI sampling & decisiveness
        'temperature':           ('float', 0.08,  0.38,  0.25),
        'vx_std':                ('float', 0.07,  0.15,  0.08),
        'wz_std':                ('float', 0.55,  1.65,  0.65),
        'time_steps':            ('int',   26,    44,    36,    2),
        'prune_distance':        ('float', 0.45,  1.10,  0.85),
        # MPPI critics (turning sharply into 35-40 cm doorways without braking!)
        'cost_critic_w':         ('float', 0.15,  2.00,  1.00),
        'path_align_w':          ('float', 0.50,  10.0,  8.00),
        'path_follow_w':         ('float', 8.00,  24.0,  14.0),
        'path_follow_offset':    ('int',   2,     10,    4,     1),
        'path_angle_w':          ('float', 0.50,  8.00,  6.00),
        'max_angle_to_furthest': ('float', 0.60,  1.57,  0.785),
        'prefer_fwd_w':          ('float', 1.00,  12.0,  2.00),
        'goal_angle_w':          ('float', 2.50,  10.0,  4.00),
        # Costmap inflation shape (keeping verified robot_radius=0.095 m & 2.5 cm local res)
        'local_inflation_r':     ('float', 0.110, 0.165, 0.140),
        'local_cost_scaling':    ('float', 10.0,  30.0,  18.0),
        'global_inflation_r':    ('float', 0.120, 0.210, 0.160),
        'global_cost_scaling':   ('float', 6.0,   22.0,  12.0),
        # Static safety filter (tight safe margin without false braking at 35 cm doorways)
        'stat_safe_dist':        ('float', 0.102, 0.125, 0.112),
        'static_horizon_sec':    ('float', 0.120, 0.280, 0.200),
    }


def apply_params_to_doc(base_doc: dict, values: Dict[str, float]) -> dict:
    doc = copy.deepcopy(base_doc)

    vx_max = round(float(values['vx_max']), 4)
    wz_max = round(float(values['wz_max']), 4)
    stat_safe = round(float(values['stat_safe_dist']), 4)
    stat_hard = round(max(0.095, stat_safe - 0.014), 4)

    fp = doc['controller_server']['ros__parameters']['FollowPath']
    fp['vx_max'] = vx_max
    fp['wz_max'] = wz_max
    fp['temperature'] = round(float(values['temperature']), 4)
    fp['vx_std'] = round(float(values['vx_std']), 4)
    fp['wz_std'] = round(float(values['wz_std']), 4)
    fp['time_steps'] = int(round(values['time_steps']))
    fp['prune_distance'] = round(float(values['prune_distance']), 4)
    fp['CostCritic']['cost_weight'] = round(float(values['cost_critic_w']), 4)
    fp['PathAlignCritic']['cost_weight'] = round(float(values['path_align_w']), 4)
    fp['PathFollowCritic']['cost_weight'] = round(float(values['path_follow_w']), 4)
    fp['PathFollowCritic']['offset_from_furthest'] = int(round(values['path_follow_offset']))
    fp['PathAngleCritic']['cost_weight'] = round(float(values['path_angle_w']), 4)
    fp['PathAngleCritic']['max_angle_to_furthest'] = round(float(values['max_angle_to_furthest']), 4)
    fp['PreferForwardCritic']['cost_weight'] = round(float(values['prefer_fwd_w']), 4)
    fp['GoalAngleCritic']['cost_weight'] = round(float(values['goal_angle_w']), 4)

    lc = doc['local_costmap']['local_costmap']['ros__parameters']
    lc['inflation_layer']['inflation_radius'] = round(float(values['local_inflation_r']), 4)
    lc['inflation_layer']['cost_scaling_factor'] = round(float(values['local_cost_scaling']), 4)

    gc = doc['global_costmap']['global_costmap']['ros__parameters']
    gc['inflation_layer']['inflation_radius'] = round(float(values['global_inflation_r']), 4)
    gc['inflation_layer']['cost_scaling_factor'] = round(float(values['global_cost_scaling']), 4)

    vs = doc['velocity_smoother']['ros__parameters']
    vs['max_velocity'] = [vx_max, 0.0, wz_max]
    vs['min_velocity'] = [float(vs['min_velocity'][0]), 0.0, -wz_max]

    sf = doc.setdefault('predictive_safety_filter', {}).setdefault('ros__parameters', {})
    sf['max_vel_x'] = vx_max
    sf['max_vel_theta'] = wz_max
    sf['stat_safe_dist'] = stat_safe
    sf['stat_hard_dist'] = stat_hard
    sf['static_horizon_sec'] = round(float(values['static_horizon_sec']), 4)
    sf['dt_step'] = 0.08

    return doc


def write_params_yamls(values: Dict[str, float], sim_out: Path, real_out: Optional[Path] = None) -> None:
    import yaml
    sim_base = yaml.safe_load(SIM_BASE_YAML.read_text(encoding='utf-8'))
    sim_out.write_text(yaml.safe_dump(apply_params_to_doc(sim_base, values), sort_keys=False), encoding='utf-8')
    if real_out is not None and REAL_BASE_YAML.exists():
        real_base = yaml.safe_load(REAL_BASE_YAML.read_text(encoding='utf-8'))
        real_out.write_text(yaml.safe_dump(apply_params_to_doc(real_base, values), sort_keys=False), encoding='utf-8')


def compute_score(rows: List[dict], vx_ref: float = 0.22) -> dict:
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
        corr_speed = sum(float(r['corridor_speed_mps']) for r in succ) / len(succ)
        mean_hes = sum(float(r['hesitation_ratio']) for r in succ) / len(succ)
        mean_rev = sum(float(r['reverse_ratio']) for r in succ) / len(succ)
        mean_jit = sum(float(r['angular_jitter']) for r in succ) / len(succ)
        clrs = [float(r['min_body_clearance_m']) for r in succ if float(r['min_body_clearance_m']) >= 0.0]
        min_clr = min(clrs) if clrs else -1.0
    else:
        total_t = 0.0
        eff_speed = 0.0
        corr_speed = 0.0
        mean_hes = 1.0
        mean_rev = 0.0
        mean_jit = 0.0
        min_clr = -1.0

    ref = max(vx_ref, 0.10)
    base = success_rate - 4.0 * collision_rate
    perf = success_rate * (
        1.00 * (eff_speed / ref)
        + 0.45 * (corr_speed / ref)
        - 0.65 * mean_hes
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
        'corridor_speed_mps': round(corr_speed, 4),
        'hesitation': round(mean_hes, 4),
        'reverse': round(mean_rev, 4),
        'jitter': round(mean_jit, 4),
        'min_body_clearance_m': round(min_clr, 4),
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
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=15)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:
            pass


def _cleanup_stray_gazebo(domain: int = 91) -> None:
    """Kill only stray Gazebo + orphaned ROS_DOMAIN_ID=<domain> sim nodes (never touches domain 30)."""
    for proc_name in ('gzserver', 'gzclient'):
        try:
            subprocess.run(['pkill', '-9', '-x', proc_name],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass
    target = f'ROS_DOMAIN_ID={domain}'.encode('ascii')
    my_pid = os.getpid()
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == my_pid:
            continue
        try:
            env_bytes = (entry / 'environ').read_bytes()
        except OSError:
            continue
        if target in env_bytes.split(b'\x00'):
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass


def evaluate_tight(
    values: Dict[str, float],
    trial_dir: Path,
    domain: int,
    goals_yaml: Path,
    min_body_clearance: float,
    max_collisions: int,
    vx_ref: float,
) -> dict:
    trial_dir.mkdir(parents=True, exist_ok=True)
    params_path = trial_dir / 'params.yaml'
    out_csv = trial_dir / 'legs.csv'
    sim_log = trial_dir / 'sim.log'
    eval_log = trial_dir / 'eval.log'

    write_params_yamls(values, params_path)
    _cleanup_stray_gazebo(domain)
    time.sleep(0.8)

    env = _sim_env(domain)
    launch_cmd = [
        'ros2', 'launch', 'tb3_predictive_nav', 'week6_pred.launch.py',
        'scenario:=tight_35cm',
        'num_obstacles:=0',
        'gui:=false',
        'rviz:=false',
        f'params_file:={params_path}',
    ]

    sim_proc = None
    with sim_log.open('w', encoding='utf-8') as sim_f:
        sim_proc = subprocess.Popen(
            launch_cmd, env=env, stdout=sim_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )
        try:
            t0 = time.monotonic()
            while True:
                text = sim_log.read_text(encoding='utf-8', errors='ignore')
                if text.count('Managed nodes are active') >= 2:
                    break
                if 'Aborting bringup.' in text:
                    raise RuntimeError(f'Nav2 bringup aborted; check {sim_log}')
                if sim_proc.poll() is not None:
                    raise RuntimeError(f'sim exited early (rc={sim_proc.returncode}); check {sim_log}')
                if time.monotonic() - t0 > 120.0:
                    raise RuntimeError(f'sim stack not ready within 120 s; check {sim_log}')
                time.sleep(1.5)

            time.sleep(4.0)

            eval_cmd = [
                sys.executable, str(EVALUATOR_SCRIPT),
                '--goals', str(goals_yaml),
                '--out', str(out_csv),
                '--min-body-clearance', str(min_body_clearance),
                '--max-collisions', str(max_collisions),
                '--ros-args', '-p', 'use_sim_time:=true',
            ]
            with eval_log.open('w', encoding='utf-8') as eval_f:
                subprocess.run(eval_cmd, env=env, stdout=eval_f, stderr=subprocess.STDOUT, timeout=1200, check=False)
        finally:
            _kill_process_group(sim_proc)
            time.sleep(1.5)
            _cleanup_stray_gazebo(domain)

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
          f'{"EffV":>7s} {"CorrV":>7s} {"Hes":>6s} {"BodyClr":>8s} {"Time":>6s}')
    for rank, t in enumerate(ranked[:top_k], 1):
        a = t.user_attrs
        tag = '*' if t.number == 0 else ' '
        print(
            f'{rank:4d} {t.number:4d}{tag} {t.value:+7.3f} '
            f'{a.get("success", 0.0)*100:5.1f}% {a.get("collision", 0.0)*100:5.1f}% '
            f'{a.get("eff_speed_mps", 0.0):6.3f}  {a.get("corridor_speed_mps", 0.0):6.3f} '
            f'{a.get("hesitation", 0.0)*100:5.1f}% {a.get("min_body_clearance_m", -1.0)*100:6.1f}cm '
            f'{a.get("total_time_s", 0.0):5.1f}s'
        )
    print('  (* = Trial 0 current smallest-margin baseline)')
    best = ranked[0]
    write_params_yamls(best.params, out_dir / 'best_params.yaml', out_dir / 'best_real_params.yaml')
    print(f'\nExported best sim  -> {out_dir / "best_params.yaml"}')
    print(f'Exported best real -> {out_dir / "best_real_params.yaml"}')


def main() -> None:
    ap = argparse.ArgumentParser(description='Continuous Optuna tuner for 35-40 cm tight corridors.')
    ap.add_argument('--study', default='tight_35cm_v1')
    ap.add_argument('--hours', type=float, default=0.0, help='0 = run until Ctrl+C')
    ap.add_argument('--trials', type=int, default=0, help='0 = run until Ctrl+C')
    ap.add_argument('--max-vx', type=float, default=0.22)
    ap.add_argument('--min-body-clearance', type=float, default=0.005,
                    help='Minimum physical Burger edge-to-wall clearance (m) before collision (default 0.005)')
    ap.add_argument('--max-collisions', type=int, default=2)
    ap.add_argument('--goals', default=str(DEFAULT_GOALS))
    ap.add_argument('--summary', action='store_true')
    ap.add_argument('--domain', type=int, default=91)
    args = ap.parse_args()

    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)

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
        sampler=optuna.samplers.TPESampler(seed=42, n_startup_trials=8, multivariate=True),
    )

    if args.summary:
        print_summary(study, out_dir)
        return

    if not study.trials:
        study.enqueue_trial(defaults)

    timeout_sec = args.hours * 3600.0 if args.hours > 0 else None
    n_trials = args.trials if args.trials > 0 else None

    print(
        f'[tight_35cm_tune] study={args.study} | running continuously until Ctrl+C | '
        f'max_vx={args.max_vx:.2f} m/s | min_body_clr={args.min_body_clearance*100:.1f} cm | domain={args.domain}',
        flush=True,
    )

    best_score = max(
        (t.value for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE),
        default=-1e9,
    )

    def objective(trial) -> float:
        nonlocal best_score
        vals: Dict[str, float] = {}
        for name, spec in space.items():
            if spec[0] == 'int':
                vals[name] = trial.suggest_int(name, spec[1], spec[2], step=spec[4])
            else:
                vals[name] = trial.suggest_float(name, spec[1], spec[2])

        trial_dir = out_dir / f'trial_{trial.number:03d}'
        last_exc = None
        for attempt in range(2):
            try:
                s = evaluate_tight(
                    values=vals,
                    trial_dir=trial_dir,
                    domain=args.domain,
                    goals_yaml=Path(args.goals),
                    min_body_clearance=args.min_body_clearance,
                    max_collisions=args.max_collisions,
                    vx_ref=args.max_vx,
                )
                break
            except Exception as exc:
                last_exc = exc
                print(f'[tight_35cm_tune] trial {trial.number:3d} attempt {attempt+1} failed: {exc}', flush=True)
                time.sleep(4.0)
        else:
            raise RuntimeError(f'trial {trial.number} failed twice: {last_exc}')

        for k in ('n', 'success', 'collision', 'timeout', 'total_time_s',
                  'eff_speed_mps', 'corridor_speed_mps', 'hesitation', 'reverse', 'jitter',
                  'min_body_clearance_m'):
            trial.set_user_attr(k, s[k])

        star = ''
        if s['score'] > best_score:
            best_score = s['score']
            write_params_yamls(vals, out_dir / 'best_params.yaml', out_dir / 'best_real_params.yaml')
            star = '  <-- NEW BEST (exported best_real_params.yaml)'

        print(
            f'[tight_35cm_tune] trial {trial.number:3d} score={s["score"]:+.3f} '
            f'succ={s["success"]*100:5.1f}% coll={s["collision"]*100:4.1f}% '
            f'eff_v={s["eff_speed_mps"]:.3f} corr_v={s["corridor_speed_mps"]:.3f} '
            f'hes={s["hesitation"]*100:4.1f}% clr={s["min_body_clearance_m"]*100:4.1f}cm '
            f't={s["total_time_s"]:4.1f}s{star}',
            flush=True,
        )
        return s['score']

    def _on_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_sigterm)

    try:
        study.optimize(objective, n_trials=n_trials, timeout=timeout_sec, catch=(RuntimeError,))
    except KeyboardInterrupt:
        print('\n[tight_35cm_tune] Stopped cleanly; all completed trials saved.', flush=True)
        _cleanup_stray_gazebo(args.domain)

    print_summary(study, out_dir)


if __name__ == '__main__':
    main()
