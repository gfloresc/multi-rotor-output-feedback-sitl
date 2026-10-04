#!/usr/bin/env python3
"""BLF_SAFE_EXT (safe extension of the position law outside the constraint set): tables and figures.

  S1 (BLF paper, scales 1.0 and 0.3, 3 repeats): paper law as reported (S1_tw35_final), paper law flown in the same
     session (BLF_SAFE_EXT 0) and safe extension (BLF_SAFE_EXT 1): RMS |e_p|, worst bound ratio per state, actuator
     saturation, share of the time with the extension active (|e_p| > rho lp or |e_v| > rho mv on some axis).
     -> results/S1_safe_ext.{md,csv}
  S3 helix with wind (BLF paper, BLF COMP=0, 3 repeats): before (S3, paper law) and after (S3ext, BLF_SAFE_EXT 1):
     RMS |e_p|, worst bound ratio, actuator saturation, repeats that lost control (bound ratio > 5).
     -> results/S3_helix_safe_ext.{md,csv}, results/paper_figures/S3/table_S3_safe_ext.tex
  Figure results/paper_figures/S3/helix_wind_safe_ext.{pdf,png}: e_p1/lp1 of every repeat of the helix with 6 m/s and
     6 m/s + gusts, before and after, BLF paper and BLF COMP=0.

usage: safe_ext_report.py [--rho 0.9]
"""
import argparse
import csv
import json
import os

import numpy as np

import paper_figures as pf  # noqa: F401  (plots.py style)
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from diag_barrier_exit import scenario

OUT = os.path.join(ROOT, 'results', 'paper_figures', 'S3')
RATIO = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']
WINDS = ['3 m/s', '6 m/s', '9 m/s', '6 m/s + gusts']
CTRLS = ['BLF paper', 'BLF COMP=0']
LOST = 5.0


def s1_runs(tag):
    p = os.path.join(ROOT, 'results', f'{tag}_summary.json')
    if not os.path.exists(p):
        return None
    v = [x for x in json.load(open(p))['variants'] if x['variant'] == '11'][0]
    return v['metrics']


def ext_active(log, seg, rho):
    """Share of the S1 window (t in [0, 6]) with |e_p| > rho lp or |e_v_hat| > rho mv on some axis."""
    S, P = scenario(log, seg)
    t = S['t_scen']
    w = (t >= 0) & (t <= 6.0)
    act = np.zeros(int(w.sum()), bool)
    for i, ax in enumerate('XYZ'):
        act |= np.abs(S[f'e_p[{i}]'][w]) > rho * P[f'BLF_LP_{ax}']
        act |= np.abs(S[f'e_v_hat[{i}]'][w]) > rho * P[f'BLF_MV_{ax}']
    return float(act.mean())


def s1_table(rho):
    rows = []
    for sc in ('1.00', '0.30'):
        for lab, tag in (('paper law (reported S1)', f'S1_tw35_final_scale{sc}'), ('paper law (this session)', f'S1_tw35_safe0_scale{sc}'),
                         ('safe extension', f'S1_tw35_safe1_scale{sc}')):
            ms = s1_runs(tag)
            if not ms:
                continue
            ok = [m for m in ms if m.get('ok')]
            R = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ok])
            k = int(np.argmax(R.max(0)))
            act = []
            for m in ok:
                log, _, seg = m['log'].partition('@')
                log = log if os.path.isabs(log) else os.path.join(ROOT, log)
                try:
                    act.append(ext_active(log, int(seg or m.get('seg', 0)), rho))
                except Exception:  # noqa: BLE001
                    pass
            rows.append(dict(scale=float(sc), law=lab, tag=tag, n=len(ms), ok=len(ok), lost=int(sum(R.max(1) > LOST)),
                             rms=[m['rms_ep'] * 1e3 for m in ok],
                             rmax=list(R.max(1)), worst=RATIO[k], per_state=list(R.max(0)), per_state_med=list(np.median(R, 0)),
                             sat=[m['sat_act'] * 100 for m in ok], mean_ep2=[m['mean_ep'][1] * 1e3 for m in ok],
                             active=[a * 100 for a in act]))
    med = lambda x, f='{:.0f}': f'{f.format(np.median(x))} [{f.format(np.min(x))}, {f.format(np.max(x))}]'
    lines = ['| scale | law | RMS \\|e_p\\| [mm] | worst bound ratio median (max) | per-state max ratio e_p1 e_p2 e_p3 / e_v1 e_v2 e_v3 / '
             'e_T1 e_T2 e_T3 | actuator sat. [%] | mean e_p2 [mm] | lost control | extension active [% of time] |', '|' + '---|' * 9]
    for r in rows:
        ps = r['per_state']
        lines.append(f"| {r['scale']:.1f} | {r['law']} | {med(r['rms'])} | {np.median(r['rmax']):.2f} ({max(r['rmax']):.2f}, {r['worst']}) | "
                     f"{ps[0]:.2f} {ps[1]:.2f} {ps[2]:.2f} / {ps[3]:.2f} {ps[4]:.2f} {ps[5]:.2f} / {ps[6]:.2f} {ps[7]:.2f} {ps[8]:.2f} | "
                     f"{np.median(r['sat']):.0f} | {np.median(r['mean_ep2']):+.0f} | {r['lost']} of {r['n']} | "
                     f"{(med(r['active'], '{:.1f}') if r['active'] else '')} |")
    md = '\n'.join(lines)
    open(os.path.join(ROOT, 'results', 'S1_safe_ext.md'), 'w').write(md + '\n')
    with open(os.path.join(ROOT, 'results', 'S1_safe_ext.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['scale', 'law', 'n', 'ok', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'rmax_med', 'rmax_max', 'worst'] + [f'max_{x}' for x in RATIO]
                   + ['sat_med_pct', 'mean_ep2_med_mm', 'active_med_pct'])
        for r in rows:
            w.writerow([r['scale'], r['law'], r['n'], r['ok'], r['lost'], np.median(r['rms']), min(r['rms']), max(r['rms']), np.median(r['rmax']),
                        max(r['rmax']), r['worst']] + list(r['per_state']) + [np.median(r['sat']), np.median(r['mean_ep2']),
                                                                               np.median(r['active']) if r['active'] else ''])
    return md, rows


def s3_rows(tag):
    p = os.path.join(ROOT, 'results', f'{tag}_runs.json')
    return json.load(open(p))['rows'] if os.path.exists(p) else []


def s3_table():
    before, after = s3_rows('S3'), s3_rows('S3ext')
    out = []
    for wind in WINDS:
        for ctrl in CTRLS:
            r = dict(wind=wind, controller=ctrl)
            for lab, R in (('before', before), ('after', after)):
                ms = [m for m in R if m['case'] == 'helix' and m['controller'] == ctrl and m['wind'] == wind]
                ok = [m for m in ms if m.get('ok')]
                if not ok:
                    continue
                RR = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ok])
                r[lab] = dict(n=len(ms), lost=sum(1 for m in ms if (not m.get('ok')) or m.get('r_max', 0) > LOST),
                              rms=[m['rms_ep'] * 1e3 for m in ok], rmax=list(RR.max(1)), worst=RATIO[int(np.argmax(RR.max(0)))],
                              sat=[m['sat_act'] * 100 for m in ok], logs=[(m['log'], m['seg'], m['rep']) for m in ok])
            out.append(r)
    med = lambda x: f'{np.median(x):.0f} [{np.min(x):.0f}, {np.max(x):.0f}]'
    cell = lambda d: (f"{med(d['rms'])} | {np.median(d['rmax']):.2f} ({max(d['rmax']):.2f}, {d['worst']}) | {np.median(d['sat']):.0f} | "
                      f"{d['lost']} of {d['n']}") if d else ' | | | '
    lines = ['| wind | controller | before: RMS \\|e_p\\| [mm] | before: worst ratio median (max) | before: act. sat. [%] | before: lost '
             '| after: RMS \\|e_p\\| [mm] | after: worst ratio median (max) | after: act. sat. [%] | after: lost |', '|' + '---|' * 10]
    for r in out:
        lines.append(f"| {r['wind']} | {r['controller']} | {cell(r.get('before'))} | {cell(r.get('after'))} |")
    md = '\n'.join(lines)
    open(os.path.join(ROOT, 'results', 'S3_helix_safe_ext.md'), 'w').write(md + '\n')
    with open(os.path.join(ROOT, 'results', 'S3_helix_safe_ext.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['wind', 'controller', 'law', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'rmax_med', 'rmax_max', 'worst', 'sat_med_pct'])
        for r in out:
            for lab in ('before', 'after'):
                d = r.get(lab)
                if d:
                    w.writerow([r['wind'], r['controller'], lab, d['n'], d['lost'], np.median(d['rms']), min(d['rms']), max(d['rms']),
                                np.median(d['rmax']), max(d['rmax']), d['worst'], np.median(d['sat'])])
    # LaTeX
    lab = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': r'BLF, COMP$=0$'}
    wl = {'3 m/s': '3 m/s', '6 m/s': '6 m/s', '9 m/s': '9 m/s', '6 m/s + gusts': r"6 m/s + gusts"}
    tl = [r'% S3 helix with wind (lateral, +y), same gains; before: paper law (errors clamped to 0.995 of the bounds); after:',
          r'% BLF_SAFE_EXT = 1 (C1 linear continuation of the barrier terms beyond 0.9 of the bounds). Median [min, max] of',
          r'% RMS |e_p| over 3 repeats, worst bound ratio median (max), repeats that lost control. scripts/safe_ext_report.py.',
          r'\begin{tabular}{llrrrrrr}', r'\toprule',
          r' & & \multicolumn{3}{c}{Law of the paper} & \multicolumn{3}{c}{Safe extension} \\',
          r'\cmidrule(lr){3-5}\cmidrule(lr){6-8}',
          r'Wind & Controller & RMS $\|e_p\|$ [mm] & Worst ratio & Losses & RMS $\|e_p\|$ [mm] & Worst ratio & Losses \\',
          r'\midrule']
    prev = None
    for r in out:
        if prev is not None and r['wind'] != prev:
            tl.append(r'\addlinespace')
        prev = r['wind']
        cells = []
        for k in ('before', 'after'):
            d = r.get(k)
            if not d:
                cells += ['--'] * 3
                continue
            rm = (r'\textbf{%.2f}' if max(d['rmax']) > 1 else '%.2f') % np.median(d['rmax']) + ' (%.2f)' % max(d['rmax'])
            cells += [med(d['rms']), rm, f"{d['lost']}/{d['n']}"]
        tl.append(f"{wl[r['wind']]} & {lab[r['controller']]} & " + ' & '.join(cells) + r' \\')
    tl += [r'\bottomrule', r'\end{tabular}']
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'table_S3_safe_ext.tex'), 'w').write('\n'.join(tl) + '\n')
    return md, out


def fig_helix(out_rows, name='helix_wind_safe_ext'):
    """e_p1/lp1 of every repeat of the helix with 6 m/s and 6 m/s + gusts, before (paper law) and after (safe
    extension), BLF paper (top) and BLF COMP=0 (bottom); red: runs that lost control (bound ratio > 5)."""
    cols = [(w, k) for w in ['6 m/s', '6 m/s + gusts'] for k in ('before', 'after')]
    fig, ax = plt.subplots(2, 4, figsize=(7.2, 4.4), sharex=True, sharey=True, layout='constrained')
    for i, ctrl in enumerate(CTRLS):
        for j, (wind, k) in enumerate(cols):
            a = ax[i, j]
            r = [x for x in out_rows if x['wind'] == wind and x['controller'] == ctrl][0]
            d = r.get(k)
            if d:
                for n, (log, seg, rep) in enumerate(d['logs']):
                    S, P = scenario(log if os.path.isabs(log) else os.path.join(ROOT, log), seg)
                    t = S['t_scen']
                    w = (t >= 0) & (t <= 8.0)
                    lost = d['rmax'][n] > LOST
                    a.plot(t[w], S['e_p[0]'][w] / P['BLF_LP_X'], color='tab:red' if lost else 'k', lw=0.8,
                           ls=['-', '--', ':'][rep % 3], label=f'rep. {rep + 1}')
                a.text(0.97, 0.04, f"losses {d['lost']}/{d['n']}", transform=a.transAxes, ha='right', va='bottom', fontsize=7.5,
                       bbox=dict(fc='white', ec='none', alpha=0.85, pad=1.0))
            for sgn in (1, -1):
                a.axhline(sgn, color='b', lw=0.7, ls='-.')
            a.set_yscale('symlog', linthresh=1.0, linscale=1.2)
            if i == 0:
                wl = wind
                a.set_title(f'{wl}\n' + ('law of the paper' if k == 'before' else r'safe extension'), fontsize=8)
            if i == 1:
                a.set_xlabel(r'$t$ [s]')
        ax[i, 0].set_ylabel((r'BLF (paper)' if ctrl == 'BLF paper' else r'BLF, COMP$=0$') + '\n' + r'$e_{p1}/l_{p1}$')
    ax[0, 0].legend(fontsize=6.5, loc='upper left')
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(OUT, f'{name}.{ext}'), dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rho', type=float, default=0.9)
    a = ap.parse_args()
    md1, _ = s1_table(a.rho)
    print(md1)
    md3, rows3 = s3_table()
    print(md3)
    if any(r.get('after') for r in rows3):
        fig_helix(rows3)


if __name__ == '__main__':
    main()
