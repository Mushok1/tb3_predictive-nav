#!/usr/bin/env python3
"""Split a record_run.py log into goals and show why the slow ones were slow.

  analyse_run.py <run.jsonl> [goal numbers for a 1 s timeline ...]
"""
import bisect
import json
import math
import sys

ev = {}
for line in open(sys.argv[1]):
    try:
        t, k, d = json.loads(line)
    except ValueError:
        continue
    ev.setdefault(k, []).append((t, d))
times = {k: [t for t, _ in v] for k, v in ev.items()}


def at(k, t, d=None):
    i = bisect.bisect_right(times.get(k, []), t) - 1
    return ev[k][i][1] if i >= 0 else d


def crossing(p):
    """x where the route crosses the box row (y = 0), or None if it does not."""
    for (ax, ay), (bx, by) in zip(p, p[1:]):
        if ay * by < 0:
            return ax + (bx - ax) * ay / (ay - by)
    return None


goals = []  # [end, t0, t1]
for t, p in ev['plan']:
    if p and (not goals or math.dist(goals[-1][0], p[-1]) > 0.35):
        goals.append([p[-1], t, t])
    if p:
        goals[-1][2] = t
for i, g in enumerate(goals):
    g[2] = goals[i + 1][1] if i + 1 < len(goals) else ev['odom'][-1][0]
print('goal end          sec  moved<2cm/s  nav-wants>5cm/s-but-stopped  switches  recoveries')
for n, (end, t0, t1) in enumerate(goals, 1):
    od = [(t, d) for t, d in ev['odom'] if t0 <= t < t1]
    still = sum(abs(d[3]) < 0.02 for _, d in od) / max(1, len(od))
    blocked = sum(abs(d[3]) < 0.02 and at('raw', t, [0, 0])[0] > 0.05 for t, d in od) / max(1, len(od))
    cr = [(t, crossing(p)) for t, p in ev['plan'] if t0 <= t < t1]
    cr = [(t, c) for t, c in cr if c is not None]
    sw = sum(abs(a[1] - b[1]) > 0.3 for a, b in zip(cr, cr[1:]))
    rec = [d[0] for t, d in ev.get('bt', []) if t0 <= t < t1 and d[1] == 'RUNNING' and d[0] in ('Wait', 'BackUp', 'Spin')]
    print(f'{n:3d} {end}  {t1-t0:5.1f}  {still:5.0%}  {blocked:5.0%}  {sw:3d}  {rec}')
    if str(n) in sys.argv[2:]:
        t = t0
        while t < t1:
            o = at('odom', t); p = at('plan', t, []); c = crossing(p)
            L = sum(math.dist(a, b) for a, b in zip(p, p[1:]))
            f = lambda k: '(%.2f,%5.2f)' % tuple(at(k, t, [0, 0]))
            gt = min((math.dist(o[:2], q) for q in at('gt', t, [])), default=9)
            trk = [k for k in at('trk', t, []) if k[5] >= .08 and k[6] >= .2]
            b = [d for s, d in ev.get('bt', []) if t <= s < t + 1 and d[0] in ('Wait', 'BackUp', 'Spin', 'FollowPath') and d[1] != 'SUCCESS']
            print(f'   {t-t0:4.0f}s at ({o[0]:5.2f},{o[1]:5.2f},{math.degrees(o[2]):4.0f}) v {o[3]:5.2f} nav {f("nav")} raw {f("raw")} '
                  f'cmd {f("cmd")} plan {L:4.1f}m via {"-" if c is None else "%.2f" % c} cyl {gt:.2f} trk {len(trk)} {b or ""}')
            t += 1
