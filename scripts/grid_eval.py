#!/usr/bin/env python3
"""Grid of gain variations evaluated in parallel SITL instances (repeats, scales); median cost per point."""
import argparse, itertools, json
import numpy as np
import sitl_tune as st
import s1_metrics

ap = argparse.ArgumentParser()
ap.add_argument('--gains', required=True)
ap.add_argument('--grid', required=True, help='json {name: [values]}')
ap.add_argument('--scales', default='0')
ap.add_argument('--reps', type=int, default=2)
ap.add_argument('--speed', type=float, default=3.0)
ap.add_argument('--batch', type=int, default=2)
ap.add_argument('--instances', type=int, default=6)
ap.add_argument('--tag', default='grid')
a = ap.parse_args()
g0 = st.load_gains(a.gains)
grid = json.loads(a.grid)
names = list(grid)
def expand(pt):
    out = {}
    for k, v in pt.items():
        if ',' in k:
            out.update(dict(zip(k.split(','), v)))
        else:
            out[k] = v
    return out


points = [expand(dict(zip(names, vals))) for vals in itertools.product(*[grid[n] for n in names])]
scales = [float(s) for s in a.scales.split(',')]
items, keys = [], []
for pi, pt in enumerate(points):
    for s in scales:
        for r in range(a.reps):
            items.append((dict(g0, **pt), s))
            keys.append((pi, s))
res = st.evaluate(items, a, g0, a.tag, {})
log = open(f'{st.TUNE_DIR}/{a.tag}.jsonl', 'a')
for (pi, s), (g, _), m in zip(keys, items, res):
    log.write(json.dumps(dict(mode='grid', point=points[pi], scale=s, gains=g, J=st.cost(m), m=m)) + '\n')
for pi, pt in enumerate(points):
    line = [f'{pt}']
    for s in scales:
        ms = [m for (pj, sj), m in zip(keys, res) if pj == pi and sj == s]
        Js = [st.cost(m) for m in ms]
        rms = [m.get('rms_ep', np.nan) * 1e3 for m in ms]
        rmax = [m.get('r_max', np.nan) for m in ms]
        line.append(f'scale {s}: J med {np.median(Js):.3f} [{", ".join(f"{j:.2f}" for j in Js)}] RMS mm {np.round(rms, 0)} rmax {np.round(rmax, 2)}')
    print(' | '.join(line), flush=True)
