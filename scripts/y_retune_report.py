#!/usr/bin/env python3
"""Short retune of the y loop (k2 = BLF_K_Y, sigma2 = BLF_SIG_Y) with the base configuration (l_p1 = 0.15 m):
table and choice (scripts/run_y_retune.sh).

Scenarios (BLF paper): S1 at scales 1.0 and 0.3, S3 helix at 6 m/s + gusts, 3 repeats. Per candidate and scenario:
RMS |e_p| median [min, max], mean y error median, worst bound ratio (base bounds) median (max), losses (campaign_metrics),
max |e_p1| [m]. Choice: no loss in the three scenarios, lowest mean RMS (mean over the scenarios of the median RMS).
Current gains (0.145, 0.342): all base-configuration runs with l_p1 = 0.15 (sweep, validation, base campaign).

usage: y_retune_report.py [--tag yret] [--cands 0.290:0.680,...]
"""
import argparse
import csv
import json
import os

import numpy as np

from campaign_metrics import fmt_med, log_seg, run_metrics, summarize
from paths import ROOT

LP = [0.15, 1.746, 1.746]
BASE = '0.145:0.342'


def s1(tags):
    out = []
    for t in tags:
        p = os.path.join(ROOT, 'results', f'{t}_summary.json')
        if os.path.exists(p):
            out += [x for x in json.load(open(p))['variants'] if x['variant'] == '11'][0]['metrics']
    return out


def s3(tags, wind='6 m/s + gusts'):
    out = []
    for t in tags:
        p = os.path.join(ROOT, 'results', f'{t}_runs.json')
        if os.path.exists(p):
            out += [m for m in json.load(open(p))['rows'] if m['controller'] == 'BLF paper' and m['case'] == 'helix' and m['wind'] == wind]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='yret')
    ap.add_argument('--cands', default='0.145:0.680,0.145:1.370,0.290:0.342,0.290:0.680,0.290:1.370,0.580:0.342,0.580:0.680,0.580:1.370')
    ap.add_argument('--base', action='store_true', help='include the current gains (all base runs)')
    a = ap.parse_args()
    out_dir = os.path.join(ROOT, 'results', 'y_retune')
    cpath = os.path.join(out_dir, 'metrics_cache.json')
    cache = json.load(open(cpath)) if os.path.exists(cpath) else {}

    def met(entries):
        res = []
        for m in entries:
            log, seg = log_seg(m)
            key = f'{os.path.relpath(log, ROOT)}@{seg}'
            if key not in cache:
                cache[key] = run_metrics(log, seg, lp=LP)
            res.append(cache[key])
        return res

    cands = ([BASE] if a.base else []) + a.cands.split(',')
    rows, agg = [], {}
    for c in cands:
        k, s = c.split(':')
        if c == BASE:
            sc = {'S1 1.0': s1(['S1_lpsweep_0.15_scale1.00', 'S1_lpval_0.15_scale1.00', 'S1_base_scale1.00']),
                  'S1 0.3': s1(['S1_lpsweep_0.15_scale0.30', 'S1_lpval_0.15_scale0.30', 'S1_base_scale0.30']),
                  'helix 6 m/s + gusts': s3(['S3lpsweep_0.15', 'S3lpval_0.15', 'S3base'])}
        else:
            sc = {'S1 1.0': s1([f'S1_{a.tag}_k{k}_s{s}_scale1.00']), 'S1 0.3': s1([f'S1_{a.tag}_k{k}_s{s}_scale0.30']),
                  'helix 6 m/s + gusts': s3([f'S3{a.tag}_k{k}_s{s}'])}
        losses, meds, ey, complete = 0, [], [], True
        for name, ent in sc.items():
            ms = met(ent)
            if not ms:
                complete = False
                continue
            sm = summarize(ms)
            sm.update(cand=c, scenario=name, mean_ey=[m['mean_ep'][1] * 1e3 for m in ms if m.get('ok')])
            rows.append(sm)
            losses += sm['lost']
            if 'rms' in sm:
                meds.append(float(np.median(sm['rms'])))
                ey.append(float(np.median(sm['mean_ey'])))
        agg[c] = dict(losses=losses, rms=float(np.mean(meds)) if meds else np.nan, mean_ey=float(np.mean(ey)) if ey else np.nan,
                      complete=complete and len(meds) == 3)
    json.dump(cache, open(cpath, 'w'), default=float)
    lines = ['| k2 : sigma2 | scenario | RMS \\|e_p\\| [mm] | mean e_p2 [mm] median | worst ratio median (max, state) | lost | '
             'actuator sat. [%] | max \\|e_p1\\| [m] median (max) |', '|' + '---|' * 8]
    for r in rows:
        if 'rms' not in r:
            lines.append(f"| {r['cand']} | {r['scenario']} | | | | {r['lost']} of {r['n']} | | |")
            continue
        lines.append(f"| {r['cand']} | {r['scenario']} | {fmt_med(r['rms'])} | {np.median(r['mean_ey']):+.0f} | "
                     f"{np.median(r['worst']):.2f} ({np.max(r['worst']):.2f}, {r['worst_state']}) | {r['lost']} of {r['n']} | "
                     f"{np.median(r['sat_act']):.0f} | {np.median(r['max_ep1']):.3f} ({np.max(r['max_ep1']):.3f}) |")
    lines += ['', '| k2 : sigma2 | losses | mean of the median RMS [mm] | mean of the median mean e_p2 [mm] | complete |', '|---|---|---|---|---|']
    for c, g in agg.items():
        lines.append(f"| {c} | {g['losses']} | {g['rms']:.0f} | {g['mean_ey']:+.0f} | {'yes' if g['complete'] else 'no'} |")
    ok = [c for c, g in agg.items() if g['complete'] and g['losses'] == 0]
    choice = min(ok, key=lambda c: agg[c]['rms']) if ok else None
    lines += ['', f'no-loss candidates: {", ".join(ok) or "none"}; lowest mean RMS: **{choice}**']
    md = '\n'.join(lines)
    open(os.path.join(out_dir, f'{a.tag}_table.md'), 'w').write(md + '\n')
    with open(os.path.join(out_dir, f'{a.tag}_table.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['cand', 'scenario', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'mean_ey_med_mm', 'worst_med', 'worst_max',
                    'worst_state', 'sat_act_med_pct', 'max_ep1_med_m', 'max_ep1_max_m'])
        for r in rows:
            if 'rms' in r:
                w.writerow([r['cand'], r['scenario'], r['n'], r['lost'], np.median(r['rms']), np.min(r['rms']), np.max(r['rms']),
                            np.median(r['mean_ey']), np.median(r['worst']), np.max(r['worst']), r['worst_state'], np.median(r['sat_act']),
                            np.median(r['max_ep1']), np.max(r['max_ep1'])])
    json.dump(dict(agg=agg, candidates=ok, choice=choice), open(os.path.join(out_dir, f'{a.tag}_choice.json'), 'w'), indent=1)
    print(md)


if __name__ == '__main__':
    main()
