#!/usr/bin/env python3
"""Smooth Continuous-Priority Space-Time VO + Geodesic Expert for BC & DAgger collection."""

import math
from typing import Tuple

import numpy as np

from .dynamic_env import DynamicTB3Env, V_MAX, W_MAX, vw_to_action, wrap_angle


class SpaceTimeVOExpert:
    """Evaluates continuous pure-pursuit velocity first (smooth, unimodal for BC!),
    and only switches to the closest safe space-time VO candidate when a conflict exists."""

    def __init__(self, horizon_sec: float = 1.45, dt_step: float = 0.145) -> None:
        vs = np.array([-0.18, -0.10, 0.0, 0.06, 0.11, 0.16, 0.20, 0.22], dtype=np.float64)
        ws = np.array([-2.2, -1.6, -1.1, -0.65, -0.30, 0.0, 0.30, 0.65, 1.1, 1.6, 2.2], dtype=np.float64)
        vg, wg = np.meshgrid(vs, ws, indexing='ij')
        self.grid_v = vg.ravel()
        self.grid_w = wg.ravel()
        n_steps = max(2, int(round(horizon_sec / dt_step)))
        self.times = np.arange(1, n_steps + 1, dtype=np.float64) * dt_step
        self.stat_steps = max(1, min(n_steps, 4))  # 0.58 s static lookahead

    def _rollout(self, rx: float, ry: float, ryaw: float, vs: np.ndarray, ws: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        v = vs[:, None]
        w = ws[:, None]
        t = self.times[None, :]
        straight = np.abs(w) < 1e-4
        w_safe = np.where(straight, 1.0, w)
        xs = np.where(
            straight,
            rx + v * t * math.cos(ryaw),
            rx + (v / w_safe) * (np.sin(ryaw + w_safe * t) - math.sin(ryaw)),
        )
        ys = np.where(
            straight,
            ry + v * t * math.sin(ryaw),
            ry - (v / w_safe) * (np.cos(ryaw + w_safe * t) - math.cos(ryaw)),
        )
        return xs, ys

    def act(self, env: DynamicTB3Env) -> np.ndarray:
        rx, ry, ryaw = env.rx, env.ry, env.ryaw
        wx, wy = env.get_lookahead_xy()
        target_ang = wrap_angle(math.atan2(wy - ry, wx - rx) - ryaw)
        target_dist = math.hypot(wx - rx, wy - ry)

        # Smooth unimodal nominal control toward geodesic lookahead
        if abs(target_ang) > 1.05:
            v_nom = 0.0
            w_nom = float(np.clip(2.0 * target_ang, -W_MAX, W_MAX))
        else:
            v_nom = float(np.clip(V_MAX * max(0.15, math.cos(target_ang)) * min(1.0, target_dist / 0.25), 0.03, V_MAX))
            w_nom = float(np.clip(2.0 * target_ang, -W_MAX, W_MAX))

        vs = np.concatenate(([v_nom], self.grid_v))
        ws = np.concatenate(([w_nom], self.grid_w))
        n_cand = vs.shape[0]
        xs, ys = self._rollout(rx, ry, ryaw, vs, ws)

        # 1. Dynamic space-time clearance to visible tracks
        tracks = env._last_tracks_odom
        min_dyn = np.full(n_cand, 10.0, dtype=np.float64)
        if tracks:
            ox0 = np.array([tr['x'] for tr in tracks], dtype=np.float64)
            oy0 = np.array([tr['y'] for tr in tracks], dtype=np.float64)
            ovx = np.array([tr['vx'] for tr in tracks], dtype=np.float64)
            ovy = np.array([tr['vy'] for tr in tracks], dtype=np.float64)
            orad = np.array([tr['radius'] for tr in tracks], dtype=np.float64)
            ox_t = ox0[None, :] + ovx[None, :] * self.times[:, None]
            oy_t = oy0[None, :] + ovy[None, :] * self.times[:, None]
            dx = xs[:, :, None] - ox_t[None, :, :]
            dy = ys[:, :, None] - oy_t[None, :, :]
            min_dyn = np.min(np.hypot(dx, dy) - orad[None, None, :], axis=(1, 2))

        # 2. Static clearance from LiDAR scan points (excluding tracked moving cylinders)
        scan = env._last_scan_72
        valid = scan < 1.50
        min_stat = np.full(n_cand, 10.0, dtype=np.float64)
        if np.any(valid):
            rv = scan[valid]
            av = env._ray_angles[valid]
            xs_b = rv * np.cos(av) - 0.032
            ys_b = rv * np.sin(av)
            c, s = math.cos(ryaw), math.sin(ryaw)
            px = rx + xs_b * c - ys_b * s
            py = ry + xs_b * s + ys_b * c
            if tracks:
                keep = np.ones(px.shape[0], dtype=bool)
                for tr in tracks:
                    rad_cut = tr['radius'] + 0.09
                    keep &= ((px - tr['x']) ** 2 + (py - tr['y']) ** 2) > (rad_cut * rad_cut)
                px, py = px[keep], py[keep]
            if px.shape[0] > 0:
                xs_s = xs[:, :self.stat_steps]
                ys_s = ys[:, :self.stat_steps]
                dx_s = xs_s[:, :, None] - px[None, None, :]
                dy_s = ys_s[:, :, None] - py[None, None, :]
                min_stat = np.min(np.hypot(dx_s, dy_s), axis=(1, 2))

        dyn_safe = 0.23
        stat_safe = 0.175

        # Pass through smooth continuous nominal velocity whenever safe!
        if min_dyn[0] >= dyn_safe and min_stat[0] >= stat_safe:
            return vw_to_action(v_nom, w_nom)

        # Otherwise choose closest safe candidate with smoothness preference
        safe_mask = (min_dyn >= dyn_safe) & (min_stat >= stat_safe)
        if np.any(safe_mask):
            idxs = np.flatnonzero(safe_mask)
            dv = vs[idxs] - v_nom
            dw = ws[idxs] - w_nom
            dw_prev = ws[idxs] - env.w
            score = (
                4.0 * (dv * dv)
                + 0.16 * (dw * dw)
                + 0.05 * (dw_prev * dw_prev)
                - 0.25 * np.minimum(min_dyn[idxs], 0.35)
                - 0.15 * np.minimum(min_stat[idxs], 0.26)
            )
            best = idxs[int(np.argmin(score))]
        else:
            wall_ok = min_stat >= 0.145
            pool = np.flatnonzero(wall_ok) if np.any(wall_ok) else np.arange(n_cand)
            worst_clr = np.minimum(min_dyn[pool], min_stat[pool])
            best = pool[int(np.argmax(worst_clr))]

        return vw_to_action(float(vs[best]), float(ws[best]))
