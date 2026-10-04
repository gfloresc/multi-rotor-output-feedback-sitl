#!/usr/bin/env python3
"""Evaluate one gain set with several (COMP, OF) variants and scales in one SITL flight per batch."""
import argparse, json, sys
import sitl_tune as st
import s1_metrics

ap = argparse.ArgumentParser()
ap.add_argument('--gains', required=True)
ap.add_argument('--variants', default='11,01,10,00', help='COMP OF [MASK] digits, e.g. 11 or 113')
ap.add_argument('--scales', default='0')
ap.add_argument('--speed', type=float, default=3.0)
ap.add_argument('--batch', type=int, default=8)
ap.add_argument('--tag', default='variants')
ap.add_argument('--instances', type=int, default=1)
ap.add_argument('--inst', type=int, default=0)
a = ap.parse_args()
g = st.load_gains(a.gains)
items = []
for v in a.variants.split(','):
    for s in a.scales.split(','):
        gv = dict(g, comp=int(v[0]), of=int(v[1]), comp_mask=int(v[2:]) if len(v) > 2 else 15)
        items.append((gv, float(s)))
res = st.evaluate(items, a, g, a.tag, {})
for (gg, s), m in zip(items, res):
    print(f"COMP={gg['comp']} OF={gg['of']} MASK={gg['comp_mask']} scale {s:.2f}: J={st.cost(m):.3f}", s1_metrics.summary(m), flush=True)
