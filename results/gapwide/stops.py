#!/usr/bin/env python3
"""Where the standing-still time goes: stops.py <run.jsonl> <goals.csv>"""
import bisect, collections, csv, json, math, sys
ev = collections.defaultdict(list)
for l in open(sys.argv[1]):
    try: t, k, d = json.loads(l)
    except ValueError: continue
    ev[k].append((t, d))
T = {k: [t for t, _ in v] for k, v in ev.items()}
def at(k, t, d):
    i = bisect.bisect_right(T.get(k, []), t) - 1
    return ev[k][i][1] if i >= 0 else d
corners = [(-.88, 0), (-.48, 0), (.135, 0), (.585, 0)]  # box edges at the two gaps (|y| <= 0.15)
sec, blocked, plans = collections.Counter(), [], []
od = ev['odom']; end = None
for (t, d), (t2, _) in zip(od, od[1:]):
    dt = min(t2 - t, .5); p = at('plan', t, []); g = p[-1] if p else None
    if g is None: continue
    n, c = at('nav', t, [0, 0]), at('cmd', t, [0, 0])
    sec['total'] += dt
    if abs(d[3]) >= .03 or abs(d[4]) >= .25: sec['moving'] += dt; continue
    rec = any(t - 3 < s <= t and b[1] == 'RUNNING' and b[0] in ('Wait', 'BackUp', 'Spin') for s, b in ev['bt'][max(0, bisect.bisect(T['bt'], t) - 40):bisect.bisect(T['bt'], t)])
    dg = math.dist(d[:2], g); at_gap = abs(d[1]) < .45
    trk = [k for k in at('trk', t, []) if k[5] >= .08 and k[6] >= .2 and math.hypot(k[0] - d[0], k[1] - d[1]) < .7]
    if rec: k = 'recovery action'
    elif abs(n[0]) > .05 or abs(n[1]) > .25: k = 'FILTER holds, ' + ('moving obstacle within 0.7 m' if trk else 'nothing moving near') + (', at gap' if at_gap else ', elsewhere')
    else: k = 'MPPI itself asks ~0, ' + ('<0.35 m from goal' if dg < .35 else 'at gap' if at_gap else 'elsewhere') + (', moving obstacle within 0.7 m' if trk else '')
    sec[k] += dt
for k, v in sec.most_common(): print(f'{v:6.1f} s {v/sec["total"]:5.1%}  {k}')
near = collections.Counter()
for t, p in ev['plan']:
    for a, b in zip(p, p[1:]):
        if a[1] * b[1] < 0:
            x = a[0] + (b[0] - a[0]) * a[1] / (a[1] - b[1]); m = min(abs(x - e) for e, _ in corners)
            near['routes through a gap'] += 1; near['closer than 0.162 m to a box edge'] += m < .162; near['closer than 0.14'] += m < .14
print(dict(near))
