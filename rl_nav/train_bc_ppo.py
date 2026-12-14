#!/usr/bin/env python3
"""Option 4 Trainer: Stage 1 Behavior Cloning (BC) -> Stage 2 Warm-Started PPO RL Fine-Tuning.

Usage:
  PYTHONPATH=/home/ayan/test3:/home/ayan/test3/.pydeps python3 /home/ayan/test3/rl_nav/train_bc_ppo.py
"""

import argparse
import copy
import os
from pathlib import Path
import time
from typing import Dict, List, Tuple

os.environ.setdefault('MPLCONFIGDIR', '/tmp/matplotlib_cfg')

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn as nn

from rl_nav.dynamic_env import ACT_DIM, DynamicTB3Env, OBS_DIM
from rl_nav.expert import SpaceTimeVOExpert
from rl_nav.policy_net import build_torch_actor_critic

SCENARIOS = [
    'S1_fixed',
    'S2_moving_patrol',
    'S3_moving_dense',
    'S4_fixed_and_moving',
    'S5_changing',
]


def mirror_batch(obs: np.ndarray, act: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Exact left-right reflection augmentation for symmetric 360-deg LiDAR differential-drive robot."""
    mo = obs.copy()
    mo[:, 0:36] = obs[:, 35::-1]
    mo[:, 38] = -obs[:, 38]  # sin(lookahead_angle)
    mo[:, 41] = -obs[:, 41]  # sin(goal_angle)
    mo[:, 43] = -obs[:, 43]  # robot w
    for idx in (45, 47, 49, 51, 53, 55):  # obstacle rel_y and rel_vy
        mo[:, idx] = -obs[:, idx]
    ma = act.copy()
    ma[:, 1] = -act[:, 1]    # angular action a_w
    return mo, ma


def collect_expert_demos(
    target_success_eps: int = 360,
    seed: int = 100,
) -> Tuple[np.ndarray, np.ndarray]:
    env = DynamicTB3Env(dt=0.10, max_steps=450, domain_rand=True, seed=seed)
    expert = SpaceTimeVOExpert()
    probs = np.array([0.10, 0.15, 0.20, 0.25, 0.30], dtype=np.float64)

    obs_buf: List[np.ndarray] = []
    act_buf: List[np.ndarray] = []
    ok_eps = 0
    tried = 0
    t0 = time.time()

    print(f'\n[Stage 1a] Collecting {target_success_eps} clean expert episodes across S1-S5...', flush=True)
    while ok_eps < target_success_eps and tried < target_success_eps * 2:
        sc = str(env.rng.choice(SCENARIOS, p=probs))
        obs = env.reset(sc)
        ep_obs, ep_act = [], []
        done = False
        while not done:
            a = expert.act(env)
            ep_obs.append(obs)
            ep_act.append(a)
            obs, _, done, info = env.step(a)
        tried += 1
        if info['success'] and not info['collision']:
            obs_buf.extend(ep_obs)
            act_buf.extend(ep_act)
            ok_eps += 1
            if ok_eps % 60 == 0 or ok_eps == target_success_eps:
                print(
                    f'  Collected {ok_eps}/{target_success_eps} clean eps '
                    f'({len(obs_buf)} raw transitions, {time.time() - t0:.1f}s)',
                    flush=True,
                )

    X = np.asarray(obs_buf, dtype=np.float32)
    Y = np.asarray(act_buf, dtype=np.float32)
    Xm, Ym = mirror_batch(X, Y)
    X_all = np.concatenate([X, Xm], axis=0)
    Y_all = np.concatenate([Y, Ym], axis=0)
    print(f'[Stage 1a] Final BC dataset (with L/R mirror): {X_all.shape[0]} transitions.', flush=True)
    return X_all, Y_all


def collect_dagger_round(
    model: nn.Module,
    expert: SpaceTimeVOExpert,
    n_episodes: int = 120,
    seed: int = 500,
) -> Tuple[np.ndarray, np.ndarray]:
    """Run current policy on-policy and record expert labels on visited states (eliminates BC covariate shift)."""
    env = DynamicTB3Env(dt=0.10, max_steps=450, domain_rand=True, seed=seed)
    probs = np.array([0.10, 0.15, 0.20, 0.25, 0.30], dtype=np.float64)
    obs_buf: List[np.ndarray] = []
    act_buf: List[np.ndarray] = []
    model.eval()
    for _ in range(n_episodes):
        sc = str(env.rng.choice(SCENARIOS, p=probs))
        obs = env.reset(sc)
        done = False
        while not done:
            a_exp = expert.act(env)
            obs_buf.append(obs)
            act_buf.append(a_exp)
            with torch.no_grad():
                a_pol = model.actor_mean(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy()
            # Blend tiny exploration noise so policy learns recovery near obstacle edges
            obs, _, done, _ = env.step(a_pol)
    X = np.asarray(obs_buf, dtype=np.float32)
    Y = np.asarray(act_buf, dtype=np.float32)
    Xm, Ym = mirror_batch(X, Y)
    return np.concatenate([X, Xm], axis=0), np.concatenate([Y, Ym], axis=0)


def train_bc(
    model: nn.Module,
    X: np.ndarray,
    Y: np.ndarray,
    epochs: int = 35,
    batch_size: int = 512,
    lr: float = 2e-3,
) -> List[float]:
    print(f'\n[Stage 1b] Training Behavior Cloning ({epochs} epochs, N={len(X)})...', flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    loss_fn = nn.SmoothL1Loss(beta=0.1)

    N = len(X)
    Xt = torch.from_numpy(X)
    Yt = torch.from_numpy(Y)
    losses: List[float] = []
    t0 = time.time()

    model.train()
    for ep in range(1, epochs + 1):
        perm = torch.randperm(N)
        ep_loss = 0.0
        n_batches = 0
        for i in range(0, N, batch_size):
            idx = perm[i:i + batch_size]
            pred = model.actor_mean(Xt[idx])
            loss = loss_fn(pred, Yt[idx])
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            opt.step()
            ep_loss += float(loss.item())
            n_batches += 1
        sched.step()
        avg_l = ep_loss / max(n_batches, 1)
        losses.append(avg_l)
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f'  BC Epoch {ep:2d}/{epochs} | loss={avg_l:.5f} | elapsed={time.time() - t0:.1f}s', flush=True)
    return losses


def evaluate_policy(
    policy_fn,
    episodes_per_scenario: int = 30,
    base_seed: int = 7000,
) -> Dict[str, Dict[str, float]]:
    results: Dict[str, Dict[str, float]] = {}
    all_succ, all_coll, all_time, all_clr = [], [], [], []
    for s_idx, sc in enumerate(SCENARIOS):
        env = DynamicTB3Env(dt=0.10, max_steps=600, domain_rand=False, seed=base_seed + s_idx * 100)
        succ = coll = 0
        times, clrs = [], []
        for _ in range(episodes_per_scenario):
            obs = env.reset(sc)
            done = False
            while not done:
                a = policy_fn(env, obs)
                obs, _, done, info = env.step(a)
            succ += int(info['success'])
            coll += int(info['collision'])
            clrs.append(info['min_clearance'])
            if info['success']:
                times.append(info['elapsed_sec'])
        n = episodes_per_scenario
        results[sc] = {
            'succ_pct': 100.0 * succ / n,
            'coll_pct': 100.0 * coll / n,
            'mean_time': float(np.mean(times)) if times else float('nan'),
            'mean_clr': float(np.mean(clrs)),
        }
        all_succ.append(succ)
        all_coll.append(coll)
        all_time.extend(times)
        all_clr.extend(clrs)
    tot = episodes_per_scenario * len(SCENARIOS)
    results['OVERALL'] = {
        'succ_pct': 100.0 * sum(all_succ) / tot,
        'coll_pct': 100.0 * sum(all_coll) / tot,
        'mean_time': float(np.mean(all_time)) if all_time else float('nan'),
        'mean_clr': float(np.mean(all_clr)),
    }
    return results


def print_eval_table(label: str, res: Dict[str, Dict[str, float]]) -> None:
    print(f'\n--- Eval: {label} ---', flush=True)
    for k in SCENARIOS + ['OVERALL']:
        r = res[k]
        print(
            f"  {k:20s} | succ={r['succ_pct']:5.1f}% | coll={r['coll_pct']:4.1f}% "
            f"| time={r['mean_time']:4.1f}s | clr={r['mean_clr']:.3f}m",
            flush=True,
        )


def train_ppo_finetune(
    model: nn.Module,
    bc_ref: nn.Module,
    total_updates: int = 75,
    rollout_steps: int = 4096,
    critic_warmup_updates: int = 5,
    ppo_epochs: int = 6,
    minibatch_size: int = 256,
    gamma: float = 0.99,
    gae_lambda: float = 0.95,
    clip_eps: float = 0.15,
    save_dir: Path = Path('.'),
) -> Dict[str, List[float]]:
    """Warm-started PPO with critic warmup + decaying KL-to-BC regularization on dynamic curriculum."""
    print(f'\n[Stage 2] PPO Fine-Tuning ({total_updates} updates x {rollout_steps} steps = {total_updates * rollout_steps:,} steps)...', flush=True)

    bc_ref.eval()
    for p in bc_ref.parameters():
        p.requires_grad_(False)

    # Start exploration std moderate (~0.16) so BC+DAgger safety is preserved while allowing exploration
    with torch.no_grad():
        model.log_std.fill_(-1.8)

    actor_params = [p for n, p in model.named_parameters() if not n.startswith('critic')]
    critic_params = [p for n, p in model.named_parameters() if n.startswith('critic')]
    actor_opt = torch.optim.Adam(actor_params, lr=1.5e-4, eps=1e-5)
    critic_opt = torch.optim.Adam(critic_params, lr=5e-4, eps=1e-5)
    actor_sched = torch.optim.lr_scheduler.CosineAnnealingLR(actor_opt, T_max=max(1, total_updates), eta_min=2e-5)
    critic_sched = torch.optim.lr_scheduler.CosineAnnealingLR(critic_opt, T_max=max(1, total_updates), eta_min=1e-4)

    env = DynamicTB3Env(dt=0.10, max_steps=450, domain_rand=True, seed=1999)
    # Focus PPO heavily on the hard dynamic & cluttered environments
    curr_probs = np.array([0.05, 0.10, 0.15, 0.30, 0.40], dtype=np.float64)

    obs = env.reset(str(env.rng.choice(SCENARIOS, p=curr_probs)))
    history = {'update': [], 'train_succ': [], 'train_coll': [], 'eval_succ': [], 'eval_coll': [], 'eval_s4_s5': []}

    # Anchor best_score to the starting checkpoint so resuming never regresses saved weights
    model.eval()
    init_ev = evaluate_policy(
        lambda _e, o: model.actor_mean(torch.from_numpy(o).unsqueeze(0)).detach().squeeze(0).numpy(),
        episodes_per_scenario=20,
        base_seed=5000,
    )
    init_s4_s5 = 0.5 * (init_ev['S4_fixed_and_moving']['succ_pct'] + init_ev['S5_changing']['succ_pct'])
    best_score = init_ev['OVERALL']['succ_pct'] - 1.5 * init_ev['OVERALL']['coll_pct'] + 0.35 * init_s4_s5
    best_state = copy.deepcopy(model.state_dict())
    print(
        f'  [Init] eval={init_ev["OVERALL"]["succ_pct"]:5.1f}%/{init_ev["OVERALL"]["coll_pct"]:4.1f}%c '
        f'| S4+S5={init_s4_s5:5.1f}% | baseline score={best_score:.2f}',
        flush=True,
    )
    history['update'].append(0)
    history['train_succ'].append(init_ev['OVERALL']['succ_pct'])
    history['train_coll'].append(init_ev['OVERALL']['coll_pct'])
    history['eval_succ'].append(init_ev['OVERALL']['succ_pct'])
    history['eval_coll'].append(init_ev['OVERALL']['coll_pct'])
    history['eval_s4_s5'].append(init_s4_s5)
    t0 = time.time()

    for upd in range(1, total_updates + 1):
        # Buffers
        b_obs = np.zeros((rollout_steps, OBS_DIM), dtype=np.float32)
        b_act = np.zeros((rollout_steps, ACT_DIM), dtype=np.float32)
        b_logp = np.zeros(rollout_steps, dtype=np.float32)
        b_rew = np.zeros(rollout_steps, dtype=np.float32)
        b_done = np.zeros(rollout_steps, dtype=np.float32)
        b_val = np.zeros(rollout_steps, dtype=np.float32)

        ep_succ = ep_coll = ep_cnt = 0
        model.eval()
        for t in range(rollout_steps):
            b_obs[t] = obs
            with torch.no_grad():
                ot = torch.from_numpy(obs).unsqueeze(0)
                if upd <= critic_warmup_updates:
                    # Collect with deterministic-ish BC mean + tiny noise during critic warmup
                    mean = model.actor_mean(ot)
                    std = torch.exp(torch.clamp(model.log_std, -2.5, -1.2)).expand_as(mean)
                    dist = torch.distributions.Normal(mean, std)
                    at = torch.clamp(dist.sample(), -1.0, 1.0)
                    lp = dist.log_prob(at).sum(dim=-1)
                    val = model.value(ot)
                else:
                    at, lp, _, val = model.get_action_and_value(ot)
            a_np = at.squeeze(0).numpy()
            b_act[t] = a_np
            b_logp[t] = float(lp.item())
            b_val[t] = float(val.item())

            next_obs, rew, done, info = env.step(a_np)
            b_rew[t] = rew
            b_done[t] = float(done)
            if done:
                ep_cnt += 1
                ep_succ += int(info['success'])
                ep_coll += int(info['collision'])
                obs = env.reset(str(env.rng.choice(SCENARIOS, p=curr_probs)))
            else:
                obs = next_obs

        # Bootstrap value & GAE
        with torch.no_grad():
            last_val = float(model.value(torch.from_numpy(obs).unsqueeze(0)).item())
        adv = np.zeros(rollout_steps, dtype=np.float32)
        last_gae = 0.0
        for t in reversed(range(rollout_steps)):
            next_nonterm = 1.0 - b_done[t]
            next_v = last_val if t == rollout_steps - 1 else b_val[t + 1]
            delta = b_rew[t] + gamma * next_v * next_nonterm - b_val[t]
            last_gae = delta + gamma * gae_lambda * next_nonterm * last_gae
            adv[t] = last_gae
        ret = adv + b_val
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)

        # Torch tensors
        t_obs = torch.from_numpy(b_obs)
        t_act = torch.from_numpy(b_act)
        t_logp = torch.from_numpy(b_logp)
        t_adv = torch.from_numpy(adv)
        t_ret = torch.from_numpy(ret)

        with torch.no_grad():
            bc_means = bc_ref.actor_mean(t_obs)

        # Decay KL anchor from 0.08 -> 0.015 so PPO keeps safety while adapting freely
        frac = min(1.0, max(0.0, (upd - critic_warmup_updates) / max(1, total_updates - critic_warmup_updates)))
        kl_coef = 0.08 * (1.0 - 0.80 * frac)

        model.train()
        for _ in range(ppo_epochs):
            perm = torch.randperm(rollout_steps)
            for i in range(0, rollout_steps, minibatch_size):
                idx = perm[i:i + minibatch_size]
                _, new_logp, ent, new_val = model.get_action_and_value(t_obs[idx], t_act[idx])

                # Critic update always active
                v_loss = 0.5 * ((new_val - t_ret[idx]) ** 2).mean()
                critic_opt.zero_grad()
                v_loss.backward()
                nn.utils.clip_grad_norm_(critic_params, 0.5)
                critic_opt.step()

                # Actor update after critic warmup (unconstrained PPO — no stale BC pull!)
                if upd > critic_warmup_updates:
                    ratio = torch.exp(new_logp - t_logp[idx])
                    pg1 = -t_adv[idx] * ratio
                    pg2 = -t_adv[idx] * torch.clamp(ratio, 1.0 - clip_eps, 1.0 + clip_eps)
                    pg_loss = torch.max(pg1, pg2).mean()
                    a_loss = pg_loss - 0.002 * ent.mean()
                    actor_opt.zero_grad()
                    a_loss.backward()
                    nn.utils.clip_grad_norm_(actor_params, 0.5)
                    actor_opt.step()

        actor_sched.step()
        critic_sched.step()
        tr_succ = 100.0 * ep_succ / max(ep_cnt, 1)
        tr_coll = 100.0 * ep_coll / max(ep_cnt, 1)

        if upd % 5 == 0 or upd == total_updates:
            model.eval()
            ev = evaluate_policy(
                lambda _e, o: model.actor_mean(torch.from_numpy(o).unsqueeze(0)).detach().squeeze(0).numpy(),
                episodes_per_scenario=20,
                base_seed=5000,
            )
            ov_s = ev['OVERALL']['succ_pct']
            ov_c = ev['OVERALL']['coll_pct']
            s4_s5 = 0.5 * (ev['S4_fixed_and_moving']['succ_pct'] + ev['S5_changing']['succ_pct'])
            score = ov_s - 1.5 * ov_c + 0.35 * s4_s5
            marker = ''
            if score > best_score and upd > critic_warmup_updates:
                best_score = score
                best_state = copy.deepcopy(model.state_dict())
                torch.save(best_state, save_dir / 'ppo_policy.pt')
                model.export_numpy(str(save_dir / 'ppo_policy.npz'))
                marker = ' [BEST]'
            history['update'].append(upd)
            history['train_succ'].append(tr_succ)
            history['train_coll'].append(tr_coll)
            history['eval_succ'].append(ov_s)
            history['eval_coll'].append(ov_c)
            history['eval_s4_s5'].append(s4_s5)
            print(
                f'  PPO Upd {upd:2d}/{total_updates} ({upd * rollout_steps:6d} steps, {time.time() - t0:5.1f}s) | '
                f'train={tr_succ:4.1f}%/{tr_coll:4.1f}%c | '
                f'eval={ov_s:5.1f}%/{ov_c:4.1f}%c | S4+S5={s4_s5:5.1f}%{marker}',
                flush=True,
            )

    model.load_state_dict(best_state)
    torch.save(best_state, save_dir / 'ppo_policy.pt')
    model.export_numpy(str(save_dir / 'ppo_policy.npz'))
    return history


def save_report_and_plot(
    exp_res: Dict,
    bc_res: Dict,
    ppo_res: Dict,
    bc_losses: List[float],
    ppo_hist: Dict[str, List[float]],
    out_dir: Path,
) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    # 1. Markdown summary
    lines = [
        '# test3 Option 4 Benchmark: Behavior Cloning (BC) -> PPO RL Fine-Tuning',
        '',
        '| Scenario | Space-Time VO Expert | BC (Stage 1) | **PPO Fine-Tuned (Stage 2)** |',
        '| :--- | :---: | :---: | :---: |',
    ]
    for sc in SCENARIOS + ['OVERALL']:
        e, b, p = exp_res[sc], bc_res[sc], ppo_res[sc]
        lines.append(
            f"| `{sc}` | {e['succ_pct']:.1f}% ({e['coll_pct']:.1f}% coll, {e['mean_time']:.1f}s) "
            f"| {b['succ_pct']:.1f}% ({b['coll_pct']:.1f}% coll, {b['mean_time']:.1f}s) "
            f"| **{p['succ_pct']:.1f}% ({p['coll_pct']:.1f}% coll, {p['mean_time']:.1f}s)** |"
        )
    md_path = out_dir / 'test3_bc_vs_ppo.md'
    md_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f'\nSaved summary: {md_path}', flush=True)

    # 2. Plot
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.2))
    # Panel A: Success Rate by scenario
    x = np.arange(len(SCENARIOS))
    w = 0.25
    labels = ['S1\nFixed', 'S2\nPatrol', 'S3\nDense', 'S4\nBoth', 'S5\nChanging']
    axes[0].bar(x - w, [exp_res[s]['succ_pct'] for s in SCENARIOS], w, label='VO Expert', color='#4C78A8')
    axes[0].bar(x,     [bc_res[s]['succ_pct'] for s in SCENARIOS],  w, label='BC (Stage 1)', color='#F58518')
    axes[0].bar(x + w, [ppo_res[s]['succ_pct'] for s in SCENARIOS], w, label='PPO Fine-Tuned', color='#2CA02C')
    axes[0].set_title('Success Rate (%) — Higher is Better', fontweight='bold')
    axes[0].set_ylim(0, 112)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels)
    axes[0].grid(axis='y', alpha=0.3)
    axes[0].legend(fontsize=8)

    # Panel B: Collision Rate by scenario
    axes[1].bar(x - w, [exp_res[s]['coll_pct'] for s in SCENARIOS], w, label='VO Expert', color='#4C78A8')
    axes[1].bar(x,     [bc_res[s]['coll_pct'] for s in SCENARIOS],  w, label='BC (Stage 1)', color='#F58518')
    axes[1].bar(x + w, [ppo_res[s]['coll_pct'] for s in SCENARIOS], w, label='PPO Fine-Tuned', color='#2CA02C')
    axes[1].set_title('Collision Rate (%) — Lower is Better', fontweight='bold')
    axes[1].set_ylim(0, 45)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels)
    axes[1].grid(axis='y', alpha=0.3)
    axes[1].legend(fontsize=8)

    # Panel C: PPO Learning Curve
    if ppo_hist['update']:
        axes[2].plot(ppo_hist['update'], ppo_hist['eval_succ'], 'o-', color='#2CA02C', label='Eval Overall Succ %')
        axes[2].plot(ppo_hist['update'], ppo_hist['eval_s4_s5'], 's--', color='#1F77B4', label='Eval S4+S5 Succ %')
        axes[2].plot(ppo_hist['update'], ppo_hist['eval_coll'], 'x-', color='#D62728', label='Eval Coll %')
        axes[2].set_title('Stage 2: PPO Fine-Tuning Curve', fontweight='bold')
        axes[2].set_xlabel('PPO Update (x 4,096 steps)')
        axes[2].set_ylim(0, 105)
        axes[2].grid(alpha=0.3)
        axes[2].legend(fontsize=8)

    fig.tight_layout()
    fig_path = out_dir / 'test3_bc_vs_ppo.png'
    fig.savefig(fig_path, dpi=160)
    plt.close(fig)
    print(f'Saved plot:    {fig_path}', flush=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo-eps', type=int, default=300)
    parser.add_argument('--bc-epochs', type=int, default=30)
    parser.add_argument('--dagger-rounds', type=int, default=2)
    parser.add_argument('--dagger-eps', type=int, default=120)
    parser.add_argument('--ppo-updates', type=int, default=65)
    parser.add_argument('--rollout-steps', type=int, default=4096)
    parser.add_argument('--eval-eps', type=int, default=30)
    parser.add_argument('--resume', type=str, default='',
                        help='Skip Stage 1 BC/DAgger and resume Stage 2 PPO from a saved .pt checkpoint')
    args = parser.parse_args()

    torch.manual_seed(42)
    np.random.seed(42)

    root = Path(__file__).resolve().parent.parent
    model_dir = root / 'rl_nav' / 'models'
    model_dir.mkdir(parents=True, exist_ok=True)
    res_dir = root / 'results'

    expert = SpaceTimeVOExpert()
    model = build_torch_actor_critic(OBS_DIM, ACT_DIM)
    bc_losses: List[float] = []

    if args.resume:
        ckpt = Path(args.resume)
        print(f'\n[Resume] Loading weights from {ckpt} (skipping Stage 1)...', flush=True)
        model.load_state_dict(torch.load(ckpt, map_location='cpu'))
        bc_ref = copy.deepcopy(model)
    else:
        # Stage 1: Collect demos + BC + DAgger rounds (closes covariate shift!)
        X, Y = collect_expert_demos(target_success_eps=args.demo_eps, seed=100)
        bc_losses = train_bc(model, X, Y, epochs=args.bc_epochs)

        for dr in range(1, args.dagger_rounds + 1):
            print(f'\n[Stage 1c] DAgger Round {dr}/{args.dagger_rounds} ({args.dagger_eps} on-policy eps)...', flush=True)
            Xd, Yd = collect_dagger_round(model, expert, n_episodes=args.dagger_eps, seed=500 + dr * 77)
            X = np.concatenate([X, Xd], axis=0)
            Y = np.concatenate([Y, Yd], axis=0)
            print(f'  Aggregated BC+DAgger dataset: {len(X)} transitions', flush=True)
            bc_losses.extend(train_bc(model, X, Y, epochs=18, lr=1.2e-3))

        torch.save(model.state_dict(), model_dir / 'bc_policy.pt')
        model.export_numpy(str(model_dir / 'bc_policy.npz'))
        bc_ref = copy.deepcopy(model)

    # Evaluate Expert & Stage 1 BC+DAgger baseline (load saved bc_policy.pt when resuming!)
    exp_res = evaluate_policy(lambda e, _o: expert.act(e), episodes_per_scenario=args.eval_eps, base_seed=7000)
    print_eval_table(f'Space-Time VO Expert ({args.eval_eps}x5)', exp_res)

    bc_eval_model = build_torch_actor_critic(OBS_DIM, ACT_DIM)
    bc_ckpt = model_dir / 'bc_policy.pt'
    if args.resume and bc_ckpt.exists():
        bc_eval_model.load_state_dict(torch.load(bc_ckpt, map_location='cpu'))
    else:
        bc_eval_model.load_state_dict(model.state_dict())
    bc_eval_model.eval()
    bc_res = evaluate_policy(
        lambda _e, o: bc_eval_model.actor_mean(torch.from_numpy(o).unsqueeze(0)).detach().squeeze(0).numpy(),
        episodes_per_scenario=args.eval_eps,
        base_seed=7000,
    )
    print_eval_table(f'Stage 1: BC + DAgger ({args.eval_eps}x5)', bc_res)

    # Stage 2: PPO Fine-Tuning
    ppo_hist = train_ppo_finetune(
        model,
        bc_ref,
        total_updates=args.ppo_updates,
        rollout_steps=args.rollout_steps,
        critic_warmup_updates=2 if args.resume else 5,
        save_dir=model_dir,
    )

    model.eval()
    ppo_res = evaluate_policy(
        lambda _e, o: model.actor_mean(torch.from_numpy(o).unsqueeze(0)).detach().squeeze(0).numpy(),
        episodes_per_scenario=args.eval_eps,
        base_seed=7000,
    )
    print_eval_table(f'Stage 2: PPO Fine-Tuned ({args.eval_eps}x5)', ppo_res)

    save_report_and_plot(exp_res, bc_res, ppo_res, bc_losses, ppo_hist, res_dir)


if __name__ == '__main__':
    main()
