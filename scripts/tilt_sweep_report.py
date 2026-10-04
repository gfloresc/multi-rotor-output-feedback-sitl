#!/usr/bin/env python3
"""Tilt sweep of the BLF paper (BLF_TILT_MAX 45, 55, 70 deg; BLF_SAFE_EXT 1, same gains) and diagnostic l_p1 = 0.2 m.

Rows: tilt x case (S1 at scales 0.3 and 1.0; S3 helix with wind 3, 6, 9 m/s and 6 m/s + gusts), 3 repeats each:
RMS |e_p| (t > 1 s) median [min, max], worst bound ratio median (max, state), repeats that lost control (bound ratio
> 5 in the metrics window t in [0, 6] s or over the whole scenario segment, braking and hold included; an S1 repeat that
started after a loss of control in the previous scenario of the flight is replaced by a re-flown one), torque saturation (share of t in [0, 6] s with the normalized torque clipped or the allocator unable to produce
the torque setpoint: sat_flags bits 19-22) median, maximum pitch error |theta - theta_f| over t in [0, 6] s [deg]
median (max). The diagnostic l_p1 = 0.2 m (tilt 70) is reported with the bound ratios against the bounds of the flight
(l_p1 = 0.2) and, in brackets, against the paper's l_p1 = 0.097 m.
70 deg = the BLF_SAFE_EXT runs of round 6 (S1_tw35_safe1_*, S3ext).

-> results/tilt_sweep/tilt_sweep_table.{md,csv}, results/paper_figures/S3/table_tilt_sweep.tex
"""
import csv
import json
import os

import numpy as np

from diag_barrier_exit import scenario
from run_S3 import pre_start_lost
from paths import ROOT

OUT = os.path.join(ROOT, 'results', 'tilt_sweep')
RATIO = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']
WINDS = ['3 m/s', '6 m/s', '9 m/s', '6 m/s + gusts']
LP_PAPER = np.array([0.097, 1.746, 1.746])
LOST = 5.0
SAT_TQ = (7 << 19) | (1 << 22)
CONFIGS = [  # label, tilt, S1 tag pattern, S3 tag
    ('45', 45, 'S1_tw35_tilt45_scale{s}', 'S3tilt45'),
    ('55', 55, 'S1_tw35_tilt55_scale{s}', 'S3tilt55'),
    ('70', 70, 'S1_tw35_safe1_scale{s}', 'S3ext'),
    ('70, l_p1 = 0.2 m', 70, None, 'S3lp02'),
]


def s1_runs(tag):
    """S1 repeats of a tag; a repeat that started after a loss of control in the same flight is replaced by the
    re-flown one (<tag>_refly, one scenario per flight) when available, otherwise dropped."""
    def load_tag(t):
        p = os.path.join(ROOT, 'results', f'{t}_summary.json')
        if not os.path.exists(p):
            return []
        return [x for x in json.load(open(p))['variants'] if x['variant'] == '11'][0]['metrics']
    ms = load_tag(tag)
    good = [m for m in ms if not contaminated(m)]
    refly = load_tag(tag + '_refly')
    return good + refly[:len(ms) - len(good)]


def s3_runs(tag, wind):
    p = os.path.join(ROOT, 'results', f'{tag}_runs.json')
    if not os.path.exists(p):
        return []
    return [m for m in json.load(open(p))['rows'] if m['case'] == 'helix' and m['controller'] == 'BLF paper' and m['wind'] == wind]


def log_seg(m):
    log, _, seg = m['log'].partition('@')
    return (log if os.path.isabs(log) else os.path.join(ROOT, log)), int(seg or m.get('seg', 0))


def extra(m):
    """From the log: torque saturation and maximum pitch error over t in [0, 6] s, position bound ratios against the
    paper bounds, and the worst bound ratio over the whole scenario segment (t in [0, 8.5] s: helix, braking and
    hold), which also catches a divergence that starts late in the metrics window."""
    log, seg = log_seg(m)
    S, P = scenario(log, seg)
    t = S['t_scen']
    w = (t >= 0) & (t <= 6.0)
    ws = t >= 0
    sf = S['sat_flags'][w].astype(np.int64)
    ep = np.column_stack([S[f'e_p[{i}]'][w] for i in range(3)])
    bounds = [P.get(f'BLF_LP_{a}') for a in 'XYZ'] + [P.get(f'BLF_MV_{a}') for a in 'XYZ'] + [P.get(f'BLF_LT_{a}') for a in 'RPY']
    E = np.column_stack([S[f'{f}[{i}]'][ws] for f in ('e_p', 'e_v', 'e_theta') for i in range(3)])
    return dict(sat_tq=float(np.mean((sf & SAT_TQ) != 0)),
                pitch_err=float(np.degrees(np.abs(S['theta[1]'][w] - S['theta_f[1]'][w]).max())),
                r_ep_paper=[float(x) for x in np.abs(ep).max(0) / LP_PAPER], lp1=float(P.get('BLF_LP_X', 0.097)),
                r_seg=float(np.nanmax(np.abs(E).max(0) / np.array(bounds))))


def contaminated(m):
    """the scenario started after a loss of control in the previous scenario of the same flight"""
    log, seg = log_seg(m)
    return seg > 0 and pre_start_lost(log, seg)


def row(cfg, case, ms):
    ok = [m for m in ms if m.get('ok')]
    if not ok:
        return None
    X = [extra(m) for m in ok]
    R = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ok])
    Rp = np.array([x['r_ep_paper'] + m['r_ev'] + m['r_eT'] for m, x in zip(ok, X)])
    k = int(np.argmax(R.max(0)))
    return dict(config=cfg, case=case, n=len(ms),
                lost=int(sum(1 for m, x in zip(ok, X) if m.get('r_max', 0) > LOST or x['r_seg'] > LOST) + len(ms) - len(ok)),
                rms=[m['rms_ep'] * 1e3 for m in ok], rmax=list(R.max(1)), worst=RATIO[k], rmax_paper=list(Rp.max(1)),
                sat_tq=[x['sat_tq'] * 100 for x in X], pitch=[x['pitch_err'] for x in X], lp1=X[0]['lp1'],
                rep1_paper=[x['r_ep_paper'][0] for x in X])


def main():
    rows = []
    for label, tilt, s1, s3 in CONFIGS:
        if s1:
            for sc in ('0.30', '1.00'):
                r = row(label, f'S1 {float(sc):.1f}', s1_runs(s1.format(s=sc)))
                if r:
                    rows.append(r)
        for wind in WINDS:
            r = row(label, f'helix {wind}', s3_runs(s3, wind))
            if r:
                rows.append(r)
    med = lambda x, f='{:.0f}': f'{f.format(np.median(x))} [{f.format(np.min(x))}, {f.format(np.max(x))}]'
    fr = lambda v: f'{v:.2f}' if v < 10 else f'{v:.0f}'
    lines = ['| tilt max [deg] | case | RMS \\|e_p\\| [mm] | worst bound ratio median (max, state) | lost control | torque sat. [%] | '
             'max pitch error [deg] median (max) |', '|' + '---|' * 7]
    for r in rows:
        paper = (f" [paper l_p1: worst {fr(np.median(r['rmax_paper']))} ({fr(max(r['rmax_paper']))}), e_p1 {fr(np.median(r['rep1_paper']))} "
                 f"({fr(max(r['rep1_paper']))})]" if abs(r['lp1'] - 0.097) > 1e-3 else '')
        lines.append(f"| {r['config']} | {r['case']} | {med(r['rms'])} | {fr(np.median(r['rmax']))} ({fr(max(r['rmax']))}, {r['worst']}){paper} | "
                     f"{r['lost']} of {r['n']} | {np.median(r['sat_tq']):.0f} | {np.median(r['pitch']):.0f} ({max(r['pitch']):.0f}) |")
    md = '\n'.join(lines)
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'tilt_sweep_table.md'), 'w').write(md + '\n')
    with open(os.path.join(OUT, 'tilt_sweep_table.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['config', 'case', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'rmax_med', 'rmax_max', 'worst',
                    'rmax_paper_med', 'rmax_paper_max', 'rep1_paper_med', 'rep1_paper_max', 'sat_tq_med_pct', 'pitch_err_med_deg',
                    'pitch_err_max_deg', 'lp1'])
        for r in rows:
            w.writerow([r['config'], r['case'], r['n'], r['lost'], np.median(r['rms']), min(r['rms']), max(r['rms']),
                        np.median(r['rmax']), max(r['rmax']), r['worst'], np.median(r['rmax_paper']), max(r['rmax_paper']),
                        np.median(r['rep1_paper']), max(r['rep1_paper']),
                        np.median(r['sat_tq']), np.median(r['pitch']), max(r['pitch']), r['lp1']])
    # LaTeX
    case_l = {'S1 0.3': 'S1, scale 0.3', 'S1 1.0': 'S1, scale 1.0', 'helix 3 m/s': 'Helix, 3 m/s',
              'helix 6 m/s': 'Helix, 6 m/s', 'helix 9 m/s': 'Helix, 9 m/s', 'helix 6 m/s + gusts': 'Helix, 6 m/s + gusts'}
    tl = [r'% Tilt sweep of the BLF paper (BLF_TILT_MAX; BLF_SAFE_EXT = 1, same gains), 3 repeats: median [min, max] of',
          r'% RMS |e_p|, worst bound ratio median (max), repeats that lost control, torque saturation, maximum pitch error',
          r'% median (max). scripts/tilt_sweep_report.py.',
          r'\begin{tabular}{llrrrrr}', r'\toprule',
          r'Max. tilt & Case & RMS $\|e_p\|$ [mm] & Worst ratio & Losses & Torque sat. [\%] & Max. pitch error [$^\circ$] \\',
          r'\midrule']
    prev = None
    for r in rows:
        if prev is not None and r['config'] != prev:
            tl.append(r'\addlinespace')
        prev = r['config']
        rm = (r'\textbf{%s}' if max(r['rmax']) > 1 else '%s') % fr(np.median(r['rmax'])) + ' (%s)' % fr(max(r['rmax']))
        tilt, _, note = r['config'].partition(',')
        cfg = f'{tilt}$^\\circ$' + (r', $l_{p1}=0.2$ m' if note else '')
        tl.append(f"{cfg} & {case_l[r['case']]} & {med(r['rms'])} & {rm} & {r['lost']}/{r['n']} & "
                  f"{np.median(r['sat_tq']):.0f} & {np.median(r['pitch']):.0f} ({max(r['pitch']):.0f}) \\\\")
    tl += [r'\bottomrule', r'\end{tabular}']
    open(os.path.join(ROOT, 'results', 'paper_figures', 'S3', 'table_tilt_sweep.tex'), 'w').write('\n'.join(tl) + '\n')
    print(md)


if __name__ == '__main__':
    main()
