#!/usr/bin/env python3
"""Single comparison table of S1 (blf_control) and S2 (PX4 cascade) runs: median [min, max] over the repeats.

Columns: RMS |e_p| (t > 1 s), max |e_p|, worst bound ratio (median and maximum over the repeats, and the
component), time in actuator/allocator saturation, mean e_p2 of every repeat, spec cost J (Sec. 6), EKF
position error vs ground truth, repeats that lost control (a bound ratio > 5).

usage: compare_table.py --row "BLF (paper)=results/S1_x_summary.json:11" [--row ...] [--csv out.csv] [--md out.md]
Rows whose summary has scale s are grouped by scale.
"""
import argparse
import csv
import json
import os

import numpy as np

import postprocess as pp
from paths import ROOT

RATIO_NAMES = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']
LOST = 5.0


def fmt_range(x, scale=1.0, f='{:.0f}'):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], float) * scale
    if not len(x):
        return 'n/a'
    return f'{f.format(np.median(x))} [{f.format(x.min())}, {f.format(x.max())}]'


def metrics_of(summary, variant):
    path = summary if os.path.isabs(summary) else os.path.join(ROOT, summary)
    S = json.load(open(path))
    v = [x for x in S['variants'] if x['variant'] == variant][0]
    out = []
    for m in v['metrics']:
        if m.get('log') and ('mean_ep' not in m) and m.get('ok'):
            log = m['log'].split('@')[0]
            m2 = pp.seg_metrics(log if os.path.isabs(log) else os.path.join(ROOT, log), m['seg'])
            m2['log'], m2['seg'] = m['log'], m['seg']
            m = m2
        out.append(m)
    return v.get('scale'), out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--row', action='append', required=True, help='LABEL=summary.json:VARIANT')
    ap.add_argument('--csv', default='')
    ap.add_argument('--md', default='')
    a = ap.parse_args()
    rows = []
    for spec in a.row:
        label, rest = spec.rsplit('=', 1)
        summary, variant = rest.rsplit(':', 1)
        scale, ms = metrics_of(summary, variant)
        ok = [m for m in ms if m.get('ok')]
        lost = sum(1 for m in ms if (not m.get('ok')) or m.get('r_max', 0) > LOST)
        ratios = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ok]) if ok else np.zeros((0, 9))
        worst_k = int(np.argmax(ratios.max(0))) if len(ratios) else 0
        rows.append(dict(scale=scale, label=label, n=len(ms), lost=lost,
                         rms=[m['rms_ep'] for m in ok], maxe=[m['max_ep'] for m in ok],
                         rmax=[m['r_max'] for m in ok], worst=RATIO_NAMES[worst_k],
                         sat=[m['sat_act'] for m in ok], ep2=[m['mean_ep'][1] for m in ok if 'mean_ep' in m],
                         J=[m['J'] for m in ok], est=[m.get('est_rms_aligned', np.nan) for m in ok]))
    rows.sort(key=lambda r: -r['scale'])
    head = ('| scale | controller | RMS \\|e_p\\| [mm] | max \\|e_p\\| [mm] | worst bound ratio (median, max) | actuator sat. [%] '
            '| mean e_p2 [mm] (repeats) | J (Sec. 6) | EKF-GT RMS [mm] | lost control |')
    lines = [head, '|' + '---|' * 10]
    for r in rows:
        rm = f"{np.median(r['rmax']):.2f}, {max(r['rmax']):.2f} ({r['worst']})" if r['rmax'] else 'n/a'
        ep2 = ', '.join(f'{v * 1e3:.0f}' for v in r['ep2']) if r['ep2'] else 'n/a'
        lines.append(f"| {r['scale']:.1f} | {r['label']} | {fmt_range(r['rms'], 1e3)} | {fmt_range(r['maxe'], 1e3)} | {rm} "
                     f"| {fmt_range(r['sat'], 100)} | {ep2} | {fmt_range(r['J'], 1, '{:.2f}')} | {fmt_range(r['est'], 1e3, '{:.1f}')} "
                     f"| {r['lost']} of {r['n']} |")
    text = '\n'.join(lines)
    print(text)
    if a.md:
        open(a.md, 'w').write(text + '\n')
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['scale', 'controller', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'max_ep_med_mm',
                        'rmax_med', 'rmax_max', 'worst', 'sat_act_med_pct', 'mean_ep2_mm', 'J_med', 'est_rms_med_mm'])
            for r in rows:
                w.writerow([r['scale'], r['label'], r['n'], r['lost'],
                            np.median(r['rms']) * 1e3 if r['rms'] else '', min(r['rms']) * 1e3 if r['rms'] else '',
                            max(r['rms']) * 1e3 if r['rms'] else '', np.median(r['maxe']) * 1e3 if r['maxe'] else '',
                            np.median(r['rmax']) if r['rmax'] else '', max(r['rmax']) if r['rmax'] else '', r['worst'],
                            np.median(r['sat']) * 100 if r['sat'] else '', ';'.join(f'{v * 1e3:.0f}' for v in r['ep2']),
                            np.median(r['J']) if r['J'] else '', np.nanmedian(r['est']) * 1e3 if r['est'] else ''])


if __name__ == '__main__':
    main()
