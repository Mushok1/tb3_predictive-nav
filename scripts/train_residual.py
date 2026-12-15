#!/usr/bin/env python3
"""Train the residual RL policy (SAC) in Gazebo with Nav2 + MPPI + prediction in the loop.

The script owns the simulation: it launches week6_pred.launch.py headless in its own ROS domain
(isolated from the real robot), trains, checkpoints, and relaunches the sim if it dies.

  python3 scripts/train_residual.py --steps 100000 --run sac_v1          # new run
  python3 scripts/train_residual.py --steps 50000  --run sac_v1 --resume # continue

Outputs (this package copy): results/rl/<run>/
  checkpoints/*.zip (+ replay buffer), final.zip, episodes.csv, tb/ (tensorboard)
At ~9.5 env steps/s, 100k steps ~ 3 h wall time.

Real-time: the policy only does inference (~1 ms) during an episode; SAC gradient steps run
between episodes while the robot is stopped (train_freq = 1 episode, gradient_steps = -1).

Safety of the start: the policy's actions are scaled by a ramp (action_scale 0.25 -> 1.0 over
--ramp-steps), and SAC starts with a small action std, so early training stays close to MPPI.
"""

import argparse
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import gymnasium as gym
import numpy as np

PKG_DIR = Path(__file__).resolve().parent.parent


class RampedActionWrapper(gym.ActionWrapper):
    """Scale residual actions by a factor that ramps from start_scale to 1.0."""

    def __init__(self, env, ramp_steps: int, start_scale: float = 0.25, start_step: int = 0):
        super().__init__(env)
        self.ramp_steps = max(ramp_steps, 1)
        self.start_scale = start_scale
        self.t = start_step

    def scale(self) -> float:
        f = min(self.t / self.ramp_steps, 1.0)
        return self.start_scale + (1.0 - self.start_scale) * f

    def action(self, act):
        self.t += 1
        return np.asarray(act, dtype=np.float32) * self.scale()


def launch_sim(domain: int, log_path: Path, extra_args=()) -> subprocess.Popen:
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
               GAZEBO_MASTER_URI=f'http://localhost:{11345 + domain}')  # own Gazebo port
    env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    cmd = ['ros2', 'launch', 'tb3_predictive_nav', 'week6_pred.launch.py', 'gui:=false',
           'rviz:=false', 'scenario:=both', 'num_obstacles:=0', 'pool_size:=5',
           'residual_mode:=train'] + list(extra_args)
    log = log_path.open('a')
    return subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid)


def kill_sim(proc: subprocess.Popen) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=20)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:  # noqa: BLE001
            pass


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=int, default=100_000)
    ap.add_argument('--run', default='sac_v1')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--domain', type=int, default=88, help='isolated ROS_DOMAIN_ID for training')
    ap.add_argument('--ramp-steps', type=int, default=20_000)
    ap.add_argument('--checkpoint-every', type=int, default=5_000)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()

    run_dir = PKG_DIR / 'results' / 'rl' / args.run
    ckpt_dir = run_dir / 'checkpoints'
    ckpt_dir.mkdir(parents=True, exist_ok=True)

    # this process talks to the training sim only
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)

    import torch
    torch.set_num_threads(2)  # leave CPU for Gazebo + Nav2
    from stable_baselines3 import SAC
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.monitor import Monitor

    from tb3_predictive_nav.residual_env import ResidualNavEnv

    ep_csv = run_dir / 'episodes.csv'
    new_csv = not ep_csv.exists()
    ep_file = ep_csv.open('a', newline='')
    ep_writer = csv.writer(ep_file)
    if new_csv:
        ep_writer.writerow(['episode', 'timesteps', 'outcome', 'return', 'length', 'elapsed',
                            'min_clearance', 'obstacles', 'mode', 'max_speed', 'action_scale'])

    class EpisodeLogger(BaseCallback):
        """Logs episodes; pauses Gazebo while SAC does its gradient steps between episodes.

        SB3 resets the env (new start + goal) *before* training, so without the pause Nav2 would
        drive the next episode with no residual for the whole training phase."""

        def __init__(self):
            super().__init__()
            self.n = 0
            self.recent = []
            self.short = 0

        def _on_rollout_end(self) -> None:
            env_core.pause()

        def _on_rollout_start(self) -> None:
            env_core.unpause()

        def _on_step(self) -> bool:
            for info in self.locals.get('infos', []):
                if 'outcome' in info:
                    self.n += 1
                    ep = info.get('episode', {})
                    self.recent = (self.recent + [info['outcome']])[-50:]
                    ep_writer.writerow([self.n, self.num_timesteps, info['outcome'],
                                        round(ep.get('r', 0.0), 2), ep.get('l', 0),
                                        info.get('elapsed'), info.get('min_clearance'),
                                        info.get('obstacles'), info.get('mode'),
                                        info.get('max_speed'), round(ramp.scale(), 3)])
                    ep_file.flush()
                    for k in ('success', 'collision', 'timeout', 'aborted'):
                        self.logger.record(f'rollout/{k}_rate_50',
                                           self.recent.count(k) / len(self.recent))
                    self.short = self.short + 1 if ep.get('l', 0) < 40 and info['outcome'] == 'timeout' else 0
                    if self.short >= 5:
                        raise RuntimeError('5 consecutive degenerate (very short timeout) episodes')
                    print(f'[ep {self.n:4d}] t={self.num_timesteps:6d} {info["outcome"]:9s} '
                          f'succ50={self.recent.count("success") / len(self.recent):.2f} '
                          f'coll50={self.recent.count("collision") / len(self.recent):.2f}', flush=True)
            if self.num_timesteps % args.checkpoint_every == 0:
                self.model.save(ckpt_dir / f'sac_{self.num_timesteps}')
                self.model.save_replay_buffer(ckpt_dir / 'replay_buffer')
            return True

    episode_logger = EpisodeLogger()  # one logger for the whole run (survives sim relaunches)
    sim_log = run_dir / 'sim.log'
    done_steps = 0
    model = None
    latest = None
    if args.resume:
        zips = sorted(ckpt_dir.glob('sac_*.zip'), key=lambda p: int(p.stem.split('_')[1]))
        latest = zips[-1] if zips else None

    while done_steps < args.steps:
        print(f'[train] launching sim (domain {args.domain})...', flush=True)
        sim = launch_sim(args.domain, sim_log)
        base_env = None
        try:
            env_core = ResidualNavEnv(seed=args.seed + done_steps)
            if not env_core.wait_until_ready(timeout=180.0):
                raise RuntimeError('sim stack not ready within 180 s')
            base_env = Monitor(env_core)
            start_step = (model.num_timesteps if model is not None else
                          (int(latest.stem.split('_')[1]) if latest else 0))
            ramp = RampedActionWrapper(base_env, args.ramp_steps, start_step=start_step)
            if model is None and latest is not None:
                model = SAC.load(latest, env=ramp, device='cpu')
                rb = ckpt_dir / 'replay_buffer.pkl'
                if rb.exists():
                    model.load_replay_buffer(rb)
                print(f'[train] resumed from {latest.name} ({model.num_timesteps} steps)', flush=True)
            elif model is None:
                model = SAC('MlpPolicy', ramp, device='cpu', seed=args.seed, verbose=0,
                            learning_rate=3e-4, buffer_size=300_000, batch_size=256,
                            gamma=0.99, tau=0.005, learning_starts=1_000,
                            # real-time sim: act at 10 Hz during the episode, learn between
                            # episodes (robot stopped), one gradient step per collected step
                            train_freq=(1, 'episode'), gradient_steps=-1, ent_coef='auto', target_entropy=-4.0,
                            policy_kwargs=dict(net_arch=[256, 256], log_std_init=-1.5),
                            tensorboard_log=str(run_dir / 'tb'))
            else:
                model.set_env(ramp)
            remaining = args.steps - done_steps
            model.learn(total_timesteps=remaining, callback=episode_logger,
                        reset_num_timesteps=False, tb_log_name='sac', progress_bar=False)
            done_steps = args.steps
        except KeyboardInterrupt:
            print('[train] interrupted - saving', flush=True)
            if model is not None:
                model.save(ckpt_dir / f'sac_{model.num_timesteps}')
                model.save_replay_buffer(ckpt_dir / 'replay_buffer')
            kill_sim(sim)
            sys.exit(0)
        except Exception as exc:  # noqa: BLE001  - sim crashed / timed out: save and relaunch
            print(f'[train] error: {exc!r} - saving and relaunching sim', flush=True)
            if model is not None:
                model.save(ckpt_dir / f'sac_{model.num_timesteps}')
                model.save_replay_buffer(ckpt_dir / 'replay_buffer')
                done_steps = model.num_timesteps
        finally:
            try:
                (base_env or env_core).close()
            except Exception:  # noqa: BLE001
                pass
            kill_sim(sim)

    model.save(run_dir / 'final')
    print(f'[train] done: {run_dir / "final.zip"}', flush=True)


if __name__ == '__main__':
    main()
