#!/usr/bin/env python3
"""Analyze Week 7 simulation & real-robot CSVs -> Markdown tables, CV lines, and plots."""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple


def load_rows(csv_path: Path) -> List[Dict]:
    rows = []
    with csv_path.open('r', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            rows.append({
                'success': str(r['success']).strip().lower() == 'true',
                'collision': str(r['collision']).strip().lower() == 'true',
                'status': r['nav2_status'].strip(),
                'elapsed_sec': float(r['elapsed_sec']),
                'path_length_m': float(r['path_length_m']),
                'min_clearance_m': float(r['min_clearance_m']),
            })
    return rows


def summarize(rows: List[Dict]) -> Dict[str, float]:
    n = len(rows)
    if n == 0:
        return {}
    succ = [r for r in rows if r['success']]
    coll = [r for r in rows if r['collision']]
    valid_clr = [r['min_clearance_m'] for r in rows if r['min_clearance_m'] > 0.0 and math.isfinite(r['min_clearance_m'])]

    mean_time = sum(r['elapsed_sec'] for r in succ) / len(succ) if succ else float('nan')
    mean_len = sum(r['path_length_m'] for r in succ) / len(succ) if succ else float('nan')
    mean_clr = sum(valid_clr) / len(valid_clr) if valid_clr else float('nan')

    return {
        'n': n,
        'success_count': len(succ),
        'success_pct': 100.0 * len(succ) / n,
        'collision_count': len(coll),
        'collision_pct': 100.0 * len(coll) / n,
        'mean_time_s': mean_time,
        'mean_len_m': mean_len,
        'mean_clr_m': mean_clr,
    }


def fmt(val: float, digits: int = 2) -> str:
    if math.isnan(val):
        return '—'
    return f'{val:.{digits}f}'


def scan_dir(folder: Path) -> Dict[Tuple[str, str], List[Dict]]:
    data: Dict[Tuple[str, str], List[Dict]] = {}
    if not folder.exists():
        return data
    for p in sorted(folder.glob('*__*.csv')):
        ctrl, scen = p.stem.split('__', 1)
        data[(ctrl, scen)] = load_rows(p)
    return data


def build_table_md(title: str, data: Dict[Tuple[str, str], List[Dict]]) -> Tuple[str, Dict[str, Dict[str, float]]]:
    if not data:
        return f'## {title}\n*No CSV files found yet.*\n', {}

    lines = [
        f'## {title}',
        '',
        '| Scenario | Controller | N | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |',
        '| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |',
    ]

    by_ctrl: Dict[str, List[Dict]] = defaultdict(list)
    scenarios = sorted({sc for _, sc in data.keys()})
    controllers = sorted({c for c, _ in data.keys()})

    for sc in scenarios:
        for ctrl in controllers:
            rows = data.get((ctrl, sc), [])
            if not rows:
                continue
            by_ctrl[ctrl].extend(rows)
            s = summarize(rows)
            lines.append(
                f"| `{sc}` | `{ctrl}` | {s['n']} | "
                f"{s['success_pct']:.1f}% ({s['success_count']}/{s['n']}) | "
                f"{s['collision_pct']:.1f}% ({s['collision_count']}) | "
                f"{fmt(s['mean_time_s'], 1)} | {fmt(s['mean_len_m'], 2)} | {fmt(s['mean_clr_m'], 3)} |"
            )

    lines.extend([
        '',
        '### Overall by Controller',
        '',
        '| Controller | Total Runs | Success (%) | Collisions (%) | Mean Time (s) | Mean Path (m) | Mean Min Clr (m) |',
        '| :--- | ---: | ---: | ---: | ---: | ---: | ---: |',
    ])

    overall_stats: Dict[str, Dict[str, float]] = {}
    for ctrl in controllers:
        s = summarize(by_ctrl[ctrl])
        overall_stats[ctrl] = s
        lines.append(
            f"| **{ctrl}** | {s['n']} | "
            f"**{s['success_pct']:.1f}%** ({s['success_count']}/{s['n']}) | "
            f"**{s['collision_pct']:.1f}%** ({s['collision_count']}) | "
            f"{fmt(s['mean_time_s'], 1)} | {fmt(s['mean_len_m'], 2)} | {fmt(s['mean_clr_m'], 3)} |"
        )

    lines.append('')
    return '\n'.join(lines), overall_stats


def try_plot(sim_data: Dict[Tuple[str, str], List[Dict]], out_dir: Path) -> None:
    if not sim_data:
        return
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import numpy as np
    except Exception:
        return

    scenarios = sorted({sc for _, sc in sim_data.keys()})
    controllers = sorted({c for c, _ in sim_data.keys()})
    x = np.arange(len(scenarios))
    width = 0.8 / max(len(controllers), 1)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5))
    for i, ctrl in enumerate(controllers):
        succ_vals = []
        coll_vals = []
        for sc in scenarios:
            s = summarize(sim_data.get((ctrl, sc), []))
            succ_vals.append(s.get('success_pct', 0.0))
            coll_vals.append(s.get('collision_pct', 0.0))
        offset = (i - (len(controllers) - 1) / 2.0) * width
        axes[0].bar(x + offset, succ_vals, width, label=ctrl)
        axes[1].bar(x + offset, coll_vals, width, label=ctrl)

    axes[0].set_title('Success Rate (%) — Higher is Better')
    axes[0].set_ylim(0, 105)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(scenarios, rotation=15, ha='right')
    axes[0].legend()
    axes[0].grid(axis='y', alpha=0.3)

    axes[1].set_title('Collision Rate (%) — Lower is Better')
    axes[1].set_ylim(0, 105)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(scenarios, rotation=15, ha='right')
    axes[1].legend()
    axes[1].grid(axis='y', alpha=0.3)

    fig.tight_layout()
    fig_path = out_dir / 'fig_sim_success_collision.png'
    fig.savefig(fig_path, dpi=150)
    plt.close(fig)
    print(f'Saved plot: {fig_path}')


def main() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description='Aggregate Week 7 CSV results into Markdown tables and plots.')
    parser.add_argument('--sim-dir', default=str(repo_root / 'results' / 'week7_sim'))
    parser.add_argument('--real-dir', default=str(repo_root / 'results' / 'week7_real'))
    parser.add_argument('--out', default=str(repo_root / 'results' / 'week7_summary.md'))
    args = parser.parse_args()

    sim_data = scan_dir(Path(args.sim_dir))
    real_data = scan_dir(Path(args.real_dir))

    sim_md, sim_overall = build_table_md('Simulation Results', sim_data)
    real_md, real_overall = build_table_md('Real TurtleBot3 Burger Results', real_data)

    cv_lines = ['## Draft CV Bullet Lines (Measured Numbers)', '']
    if 'mppi' in sim_overall and 'mppi_pred' in sim_overall:
        m = sim_overall['mppi']
        p = sim_overall['mppi_pred']
        total_sim = sum(int(v['n']) for v in sim_overall.values())
        cv_lines.append(
            f"- Built a ROS 2 Humble predictive dynamic-obstacle navigation stack (DBSCAN + 2D Kalman tracker + "
            f"custom C++ expiring Nav2 costmap plugin) on TurtleBot3 Burger, reducing simulated collision rate "
            f"from **{m['collision_pct']:.1f}%** (reactive MPPI) to **{p['collision_pct']:.1f}%** (MPPI + 2 s prediction) "
            f"and raising success rate from **{m['success_pct']:.1f}%** to **{p['success_pct']:.1f}%** across {total_sim} trials."
        )
    if real_overall:
        total_real = sum(int(v['n']) for v in real_overall.values())
        parts = [f"{k}: {v['success_pct']:.0f}% success / {v['collision_pct']:.0f}% coll" for k, v in real_overall.items()]
        cv_lines.append(
            f"- Validated on physical TurtleBot3 Burger hardware across {total_real} real-world trials ({'; '.join(parts)})."
        )

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    full_md = '# Week 7 Experiment Summary\n\n' + sim_md + '\n' + real_md + '\n' + '\n'.join(cv_lines) + '\n'
    out_path.write_text(full_md, encoding='utf-8')
    print(full_md)
    print(f'Summary saved: {out_path}')

    try_plot(sim_data, out_path.parent)


if __name__ == '__main__':
    main()
