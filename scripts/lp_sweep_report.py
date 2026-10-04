#!/usr/bin/env python3
"""Sweep of BLF_LP_X (scripts/run_lp_sweep.sh): table and choice of l_p1.

Scenarios (BLF paper, 70 deg, BLF_SAFE_EXT 1, same gains, 3 repeats): S1 at scales 1.0 and 0.3, S3 helix at 6 m/s and at
6 m/s + gusts. Per value and scenario: RMS |e_p| median [min, max], worst bound ratio (bounds in force: l_p1 = value)
median (max), repeats that lost control (campaign_metrics: ratio > 5 against the paper bounds, window or whole segment),
actuator saturation, max |e_p1| [m] median (max).
Choice (user's rule): candidates = values without any loss in the four scenarios; among them the lowest RMS (mean over
the scenarios of the median RMS); values within 10 % of that RMS count as close and the smallest of them is chosen.

usage: lp_sweep_report.py [--tag lpsweep] [--values 0.10,0.12,...] [--out results/lp_sweep]
"""
import argparse
import csv
import json
import os

import numpy as np

from campaign_metrics import fmt_med, fmt_ratio, log_seg, run_metrics, summarize
from paths import ROOT

CLOSE = 0.10


def s1_list(tag):
    p = os.path.join(ROOT, 'results', f'{tag}_summary.json')
    if not os.path.exists(p):
        return []
    return [x for x in json.load(open(p))['variants'] if x['variant'] == '11'][0]['metrics']


def s3_list(tag, wind):
    p = os.path.join(ROOT, 'results', f'{tag}_runs.json')
    if not os.path.exists(p):
        return []
    return [m for m in json.load(open(p))['rows'] if m['controller'] == 'BLF paper' and m['case'] == 'helix' and m['wind'] == wind]


def metrics_cached(entries, lp, cache):
    out = []
    for m in entries:
        log, seg = log_seg(m)
        key = f'{os.path.relpath(log, ROOT)}@{seg}@{lp[0]:.3f}'
        if key not in cache:
            cache[key] = run_metrics(log, seg, lp=lp)
        out.append(cache[key])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='lpsweep')
    ap.add_argument('--values', default='0.10,0.12,0.15,0.18,0.20,0.25')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'lp_sweep'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cpath = os.path.join(a.out, 'metrics_cache.json')
    cache = json.load(open(cpath)) if os.path.exists(cpath) else {}
    scen = [('S1 1.0', lambda v: s1_list(f'S1_{a.tag}_{v}_scale1.00')), ('S1 0.3', lambda v: s1_list(f'S1_{a.tag}_{v}_scale0.30')),
            ('helix 6 m/s', lambda v: s3_list(f'S3{a.tag}_{v}', '6 m/s')),
            ('helix 6 m/s + gusts', lambda v: s3_list(f'S3{a.tag}_{v}', '6 m/s + gusts'))]
    rows, agg = [], {}
    for v in a.values.split(','):
        lp = [float(v), 1.746, 1.746]
        losses, rms_meds, complete = 0, [], True
        for name, get in scen:
            ms = metrics_cached(get(v), lp, cache)
            if not ms:
                complete = False
                continue
            s = summarize(ms)
            s.update(value=v, scenario=name)
            rows.append(s)
            losses += s['lost']
            if 'rms' in s:
                rms_meds.append(float(np.median(s['rms'])))
        agg[v] = dict(losses=losses, rms=float(np.mean(rms_meds)) if rms_meds else np.nan, complete=complete and len(rms_meds) == len(scen))
    json.dump(cache, open(cpath, 'w'), default=float)
    lines = ['| l_p1 [m] | scenario | RMS \\|e_p\\| [mm] | worst bound ratio (l_p1 in force) median (max) | lost control | '
             'actuator sat. [%] | max \\|e_p1\\| [m] median (max) |', '|' + '---|' * 7]
    for s in rows:
        if 'rms' not in s:
            lines.append(f"| {s['value']} | {s['scenario']} | | | {s['lost']} of {s['n']} | | |")
            continue
        lines.append(f"| {s['value']} | {s['scenario']} | {fmt_med(s['rms'])} | {fmt_ratio(s['worst'])} ({s['worst_state']}) | "
                     f"{s['lost']} of {s['n']} | {np.median(s['sat_act']):.0f} | {np.median(s['max_ep1']):.3f} ({np.max(s['max_ep1']):.3f}) |")
    lines += ['', '| l_p1 [m] | losses (4 scenarios x 3) | mean of the median RMS [mm] | complete |', '|---|---|---|---|']
    for v, g in agg.items():
        lines.append(f"| {v} | {g['losses']} | {g['rms']:.0f} | {'yes' if g['complete'] else 'no'} |")
    cand = [v for v, g in agg.items() if g['complete'] and g['losses'] == 0]
    choice = None
    if cand:
        best = min(cand, key=lambda v: agg[v]['rms'])
        close = [v for v in cand if agg[v]['rms'] <= (1.0 + CLOSE) * agg[best]['rms']]
        choice = min(close, key=float)
        lines += ['', f'candidates (no loss): {", ".join(cand)}; lowest RMS: {best} ({agg[best]["rms"]:.0f} mm); within '
                      f'{CLOSE * 100:.0f} %: {", ".join(close)}; chosen (smallest of those): **{choice}**']
    else:
        lines += ['', 'no value without losses']
    md = '\n'.join(lines)
    open(os.path.join(a.out, f'{a.tag}_table.md'), 'w').write(md + '\n')
    with open(os.path.join(a.out, f'{a.tag}_table.csv'), 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['lp1', 'scenario', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'worst_med', 'worst_max', 'worst_state',
                     'sat_act_med_pct', 'max_ep1_med_m', 'max_ep1_max_m'])
        for s in rows:
            if 'rms' in s:
                wr.writerow([s['value'], s['scenario'], s['n'], s['lost'], np.median(s['rms']), np.min(s['rms']), np.max(s['rms']),
                             np.median(s['worst']), np.max(s['worst']), s['worst_state'], np.median(s['sat_act']),
                             np.median(s['max_ep1']), np.max(s['max_ep1'])])
    json.dump(dict(agg=agg, candidates=cand, choice=choice, close=CLOSE), open(os.path.join(a.out, f'{a.tag}_choice.json'), 'w'), indent=1)
    print(md)


if __name__ == '__main__':
    main()
