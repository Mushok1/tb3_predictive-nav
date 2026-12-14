#!/usr/bin/env python3
"""PyTorch Actor-Critic network + zero-dependency pure-NumPy inference export for ROS 2."""

from pathlib import Path
from typing import Tuple

import numpy as np


def _silu_np(x: np.ndarray) -> np.ndarray:
    return x / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


def _layernorm_np(x: np.ndarray, weight: np.ndarray, bias: np.ndarray, eps: float = 1e-5) -> np.ndarray:
    mean = np.mean(x, axis=-1, keepdims=True)
    var = np.var(x, axis=-1, keepdims=True)
    return ((x - mean) / np.sqrt(var + eps)) * weight + bias


class NumpyPolicy:
    """Pure-NumPy deterministic policy loader (<0.08 ms/tick, zero PyTorch dependency in ROS 2)."""

    def __init__(self, npz_path: str) -> None:
        data = np.load(npz_path)
        self.w0 = data['w0'].astype(np.float32)
        self.b0 = data['b0'].astype(np.float32)
        self.ln0_w = data['ln0_w'].astype(np.float32)
        self.ln0_b = data['ln0_b'].astype(np.float32)

        self.w1 = data['w1'].astype(np.float32)
        self.b1 = data['b1'].astype(np.float32)
        self.ln1_w = data['ln1_w'].astype(np.float32)
        self.ln1_b = data['ln1_b'].astype(np.float32)

        self.w2 = data['w2'].astype(np.float32)
        self.b2 = data['b2'].astype(np.float32)

        self.w_out = data['w_out'].astype(np.float32)
        self.b_out = data['b_out'].astype(np.float32)

    def act(self, obs: np.ndarray) -> np.ndarray:
        x = obs.astype(np.float32)
        x = _silu_np(_layernorm_np(x @ self.w0.T + self.b0, self.ln0_w, self.ln0_b))
        x = _silu_np(_layernorm_np(x @ self.w1.T + self.b1, self.ln1_w, self.ln1_b))
        x = _silu_np(x @ self.w2.T + self.b2)
        return np.tanh(x @ self.w_out.T + self.b_out)


def build_torch_actor_critic(obs_dim: int = 56, act_dim: int = 2):
    """Lazily import torch so ROS 2 nodes can import NumpyPolicy without torch installed."""
    import torch
    import torch.nn as nn

    class NavActorCritic(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            # Actor trunk (matches NumpyPolicy layer-for-layer)
            self.fc0 = nn.Linear(obs_dim, 128)
            self.ln0 = nn.LayerNorm(128)
            self.fc1 = nn.Linear(128, 128)
            self.ln1 = nn.LayerNorm(128)
            self.fc2 = nn.Linear(128, 64)
            self.act_head = nn.Linear(64, act_dim)
            self.log_std = nn.Parameter(torch.full((act_dim,), -1.2))

            # Separate critic trunk for stable PPO value estimation during BC warm-start
            self.critic = nn.Sequential(
                nn.Linear(obs_dim, 128),
                nn.LayerNorm(128),
                nn.SiLU(),
                nn.Linear(128, 128),
                nn.LayerNorm(128),
                nn.SiLU(),
                nn.Linear(128, 1),
            )

        def actor_mean(self, obs: torch.Tensor) -> torch.Tensor:
            x = torch.nn.functional.silu(self.ln0(self.fc0(obs)))
            x = torch.nn.functional.silu(self.ln1(self.fc1(x)))
            x = torch.nn.functional.silu(self.fc2(x))
            return torch.tanh(self.act_head(x))

        def value(self, obs: torch.Tensor) -> torch.Tensor:
            return self.critic(obs).squeeze(-1)

        def get_action_and_value(
            self, obs: torch.Tensor, action: torch.Tensor = None
        ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
            mean = self.actor_mean(obs)
            std = torch.exp(torch.clamp(self.log_std, -2.5, 0.2)).expand_as(mean)
            dist = torch.distributions.Normal(mean, std)
            if action is None:
                action = torch.clamp(dist.sample(), -1.0, 1.0)
            log_prob = dist.log_prob(action).sum(dim=-1)
            entropy = dist.entropy().sum(dim=-1)
            val = self.value(obs)
            return action, log_prob, entropy, val

        def export_numpy(self, out_npz: str) -> None:
            Path(out_npz).parent.mkdir(parents=True, exist_ok=True)
            np.savez(
                out_npz,
                w0=self.fc0.weight.detach().cpu().numpy(),
                b0=self.fc0.bias.detach().cpu().numpy(),
                ln0_w=self.ln0.weight.detach().cpu().numpy(),
                ln0_b=self.ln0.bias.detach().cpu().numpy(),
                w1=self.fc1.weight.detach().cpu().numpy(),
                b1=self.fc1.bias.detach().cpu().numpy(),
                ln1_w=self.ln1.weight.detach().cpu().numpy(),
                ln1_b=self.ln1.bias.detach().cpu().numpy(),
                w2=self.fc2.weight.detach().cpu().numpy(),
                b2=self.fc2.bias.detach().cpu().numpy(),
                w_out=self.act_head.weight.detach().cpu().numpy(),
                b_out=self.act_head.bias.detach().cpu().numpy(),
            )

    return NavActorCritic()
