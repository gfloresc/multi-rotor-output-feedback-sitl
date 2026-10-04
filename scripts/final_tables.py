#!/usr/bin/env python3
"""Tables of the base configuration with the chosen l_p1 (S1, S2, S3; 3 repeats), all with the same bounds:
base l_p1 for e_p1, the paper's bounds otherwise (scripts/campaign_metrics.py):

  RMS |e_p| [mm] median [min, max]; worst bound ratio median (max) and its state; repeats that lost control (ratio > 5
  against the paper bounds, window or whole segment); actuator saturation [% of t in [0, 6] s] median; max |e_p1| [m]
  median (max).

Runs: S1 results/S1_base_scale{1.00,0.30} (BLF paper '11', BLF COMP=0 '01'); S2 results/S2_base_px4_tuned_scale* (PX4
tuned) and, for reference, results/S2_px4_factory_scale* (round 4 flights; PX4 does not use l_p1); S3 results/S3base_runs.json.
-> <out>/table_final.{md,csv}, <out>/table_S1_S2.tex, <out>/table_S3.tex

usage: final_tables.py --lp1 0.15 [--out results/paper_figures/final]
"""
import argparse
import csv
import json
import os

import numpy as np

from campaign_metrics import fmt_med, log_seg, run_metrics, summarize
from paths import ROOT

WINDS = ['3 m/s', '6 m/s', '9 m/s', '6 m/s + gusts']
S3CTRL = ['BLF paper', 'BLF COMP=0', 'PX4 tuned']
LAB = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': 'BLF, COMP=0', 'PX4 tuned': 'PX4 tuned', 'PX4 factory': 'PX4 factory'}
TEX = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': r'BLF, COMP$=0$', 'PX4 tuned': 'PX4 tuned', 'PX4 factory': r"PX4 factory$^\dagger$"}


def s1_entries(path, variant):
    p = os.path.join(ROOT, path)
    if not os.path.exists(p):
        return []
    v = [x for x in json.load(open(p))['variants'] if x['variant'] == variant]
    return v[0]['metrics'] if v else []


def metrics(entries, lp, cache):
    out = []
    for m in entries:
        log, seg = log_seg(m)
        key = f'{os.path.relpath(log, ROOT)}@{seg}@{lp[0]:.3f}'
        if key not in cache:
            cache[key] = run_metrics(log, seg, lp=lp)
        out.append(cache[key])
    return out


def fr(v):
    return f'{v:.2f}' if v < 10 else f'{v:.0f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lp1', type=float, required=True)
    ap.add_argument('--suffix', default='', help='campaign tag suffix (S1_base<suffix>_*, S2_base<suffix>_*, S3base<suffix>)')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_figures', 'final'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    lp = [a.lp1, 1.746, 1.746]
    cpath = os.path.join(a.out, 'metrics_cache.json')
    cache = json.load(open(cpath)) if os.path.exists(cpath) else {}
    rows = []
    for sc in ('1.00', '0.30'):
        for ctrl, path, var in (('BLF paper', f'results/S1_base{a.suffix}_scale{sc}_summary.json', '11'),
                                ('BLF COMP=0', f'results/S1_base{a.suffix}_scale{sc}_summary.json', '01'),
                                ('PX4 tuned', f'results/S2_base{a.suffix}_px4_tuned_scale{sc}_summary.json', '11'),
                                ('PX4 factory', f'results/S2_px4_factory_scale{sc}_summary.json', '11')):
            s = summarize(metrics(s1_entries(path, var), lp, cache))
            s.update(group='S1/S2', case=f'S1, scale {float(sc):.1f}', controller=ctrl)
            rows.append(s)
    p3 = os.path.join(ROOT, 'results', f'S3base{a.suffix}_runs.json')
    R3 = json.load(open(p3))['rows'] if os.path.exists(p3) else []
    for case in ('hover', 'helix'):
        for wind in WINDS:
            for ctrl in S3CTRL:
                ent = [m for m in R3 if m['controller'] == ctrl and m['case'] == case and m['wind'] == wind]
                s = summarize(metrics(ent, lp, cache))
                s.update(group='S3', case=f"{'hover' if case == 'hover' else 'helix'}, {wind}", controller=ctrl)
                rows.append(s)
    json.dump(cache, open(cpath, 'w'), default=float)
    # markdown / csv
    lines = [f'Bounds for the ratios: l_p1 = {a.lp1:.3f} m (base), paper bounds otherwise. Losses: ratio > 5 against the paper bounds.',
             '', '| scenario | case | controller | RMS \\|e_p\\| [mm] | worst bound ratio median (max, state) | lost control | '
             'actuator sat. [%] | max \\|e_p1\\| [m] median (max) |', '|' + '---|' * 8]
    for s in rows:
        if 'rms' not in s:
            lines.append(f"| {s['group']} | {s['case']} | {LAB[s['controller']]} | | | {s['lost']} of {s['n']} | | |")
            continue
        lines.append(f"| {s['group']} | {s['case']} | {LAB[s['controller']]} | {fmt_med(s['rms'])} | {fr(np.median(s['worst']))} "
                     f"({fr(np.max(s['worst']))}, {s['worst_state']}) | {s['lost']} of {s['n']} | {np.median(s['sat_act']):.0f} | "
                     f"{np.median(s['max_ep1']):.3f} ({np.max(s['max_ep1']):.3f}) |")
    lines.append('')
    lines.append('PX4 factory: round-4 flights (S2_px4_factory), not re-flown (PX4 does not use l_p1); ratios recomputed with the base bounds.')
    md = '\n'.join(lines)
    open(os.path.join(a.out, 'table_final.md'), 'w').write(md + '\n')
    with open(os.path.join(a.out, 'table_final.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['scenario', 'case', 'controller', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'worst_med', 'worst_max',
                    'worst_state', 'sat_act_med_pct', 'max_ep1_med_m', 'max_ep1_max_m', 'lp1_base'])
        for s in rows:
            if 'rms' in s:
                w.writerow([s['group'], s['case'], s['controller'], s['n'], s['lost'], np.median(s['rms']), np.min(s['rms']), np.max(s['rms']),
                            np.median(s['worst']), np.max(s['worst']), s['worst_state'], np.median(s['sat_act']), np.median(s['max_ep1']),
                            np.max(s['max_ep1']), a.lp1])
    # LaTeX
    def tex_rows(sel, first_col):
        out, prev = [], None
        for s in sel:
            if 'rms' not in s:
                continue
            if prev is not None and s['case'] != prev:
                out.append(r'\addlinespace')
            prev = s['case']
            rm = (r'\textbf{%s}' if np.max(s['worst']) > 1 else '%s') % fr(np.median(s['worst'])) + ' (%s)' % fr(np.max(s['worst']))
            out.append(f"{first_col(s)} & {TEX[s['controller']]} & {fmt_med(s['rms'])} & {rm} & {s['lost']}/{s['n']} & "
                       f"{np.median(s['sat_act']):.0f} & {np.median(s['max_ep1']):.3f} ({np.max(s['max_ep1']):.3f}) \\\\")
        return out
    head = [r'\begin{tabular}{llrrrrr}', r'\toprule',
            r'%s & Controller & RMS $\|e_p\|$ [mm] & Worst ratio & Losses & Saturation [\%%] & $\max|e_{p1}|$ [m] \\', r'\midrule']
    note = [f'% Base configuration: l_p1 = {a.lp1:.3f} m in the law (BLF_LP_X), paper bounds otherwise; BLF_SAFE_EXT = 1, tilt 70 deg.',
            '% 3 repeats: median [min, max] of RMS |e_p| (t > 1 s); worst bound ratio (same bounds for every controller) median',
            '% (max), bold when the max exceeds 1; losses of control (ratio > 5 against the paper bounds); actuator saturation',
            '% (median time fraction); max |e_p1| median (max). Generated by scripts/final_tables.py.']
    s12 = [s for s in rows if s['group'] == 'S1/S2']
    t12 = note + ['% dagger: PX4 factory flights of round 4 (PX4 does not use l_p1).'] + \
        [head[0], head[1], head[2] % 'Scale', head[3]] + tex_rows(s12, lambda s: s['case'].split('scale ')[1]) + [r'\bottomrule', r'\end{tabular}']
    open(os.path.join(a.out, 'table_S1_S2.tex'), 'w').write('\n'.join(t12) + '\n')
    s3r = [s for s in rows if s['group'] == 'S3']
    t3 = note + [head[0], head[1], head[2] % 'Case', head[3]] + \
        tex_rows(s3r, lambda s: s['case'].replace('helix', 'Helix').replace('hover', 'Hover')) + \
        [r'\bottomrule', r'\end{tabular}']
    open(os.path.join(a.out, 'table_S3.tex'), 'w').write('\n'.join(t3) + '\n')
    print(md)


if __name__ == '__main__':
    main()
