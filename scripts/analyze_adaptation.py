#!/usr/bin/env python3
"""Summarize randomized adaptation manifest into controller/scenario metrics."""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifest', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    groups = defaultdict(list)
    with a.manifest.open(newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            groups[(row['scenario'], row['controller'])].append(row)
    lines = ['# Randomized Simulation Results', '', f'Source manifest: `{a.manifest}`', '',
             '| Scenario | Controller | N | Success | Collisions | Mean successful time (s) | Mean path (m) | Mean clearance (m) |',
             '|---|---:|---:|---:|---:|---:|---:|---:|']
    for (scenario, controller), rows in sorted(groups.items()):
        n = len(rows)
        successes = [r for r in rows if r['success'].lower() == 'true']
        collisions = sum(r['collision'].lower() == 'true' for r in rows)
        def mean(items):
            vals = [float(x) for x in items if x not in ('', '-1') and math.isfinite(float(x))]
            return sum(vals) / len(vals) if vals else float('nan')
        time_s = mean([r['elapsed_sec'] for r in successes])
        path = mean([r['path_length_m'] for r in successes])
        clearance = mean([r['min_clearance_m'] for r in rows])
        lines.append(f'| {scenario} | {controller} | {n} | {len(successes)/n:.1%} | {collisions/n:.1%} | {time_s:.1f} | {path:.2f} | {clearance:.3f} |')
    lines += ['', '## Paired comparison', '',
              'Episodes are paired by episode ID, which gives both controllers identical sampled conditions.', '',
              '| Scenario | Paired N | MPPI collisions | MPPI+prediction collisions | Prediction collision change |',
              '|---|---:|---:|---:|---:|']
    by_pair = defaultdict(dict)
    for (scenario, controller), rows in groups.items():
        for r in rows:
            by_pair[(scenario, r['episode'])][controller] = r
    for scenario in sorted({k[0] for k in by_pair}):
        pairs = [v for (s, _), v in by_pair.items() if s == scenario and 'mppi' in v and 'mppi_pred' in v]
        if not pairs:
            continue
        m = sum(x['mppi']['collision'].lower() == 'true' for x in pairs)
        pred = sum(x['mppi_pred']['collision'].lower() == 'true' for x in pairs)
        delta = (pred-m)/len(pairs)
        lines.append(f'| {scenario} | {len(pairs)} | {m} ({m/len(pairs):.1%}) | {pred} ({pred/len(pairs):.1%}) | {delta:+.1%} |')
    report = '\n'.join(lines) + '\n'
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(report, encoding='utf-8')
    print(report, end='')


if __name__ == '__main__':
    main()
