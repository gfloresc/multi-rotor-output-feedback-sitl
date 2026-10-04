#!/usr/bin/env python3
"""Gust-intensity sweep of S3 (run_S3.py --tag S3gust): hover and helix, mean wind 6 m/s toward +y with 1-cosine
gusts of +-3, +-6, +-9 m/s and 9 m/s with +-6 m/s; BLF paper, BLF COMP=0, PX4 default (factory gains, MPC_Z_VEL_MAX_DN
3 m/s), PX4 tuned; 3 repetitions, one scenario per flight, no gain retuned.

Metrics per run (campaign_metrics.run_metrics, same bounds for every controller: base l_p1 = 0.15 m, paper bounds
otherwise): RMS |e_p| over (1, 6] s, max ||e_p|| over [0, 6] s, max |e_p1| over [0, 6] s against the paper bound
0.097 m, loss (bound ratio > 5 w.r.t. the paper bounds in [0, 6] s or over the whole segment), actuator and torque
saturation share over [0, 6] s. Also max tilt over the segment (physical loss-of-control check).

Outputs: results/gust_sweep/gust_sweep_table.{md,csv}, gust_sweep_choice.json (per case, most intense profile with no
loss for any controller, used for the videos v2) and results/paper_figures/final_v3/S3/rms_vs_gust.{pdf,png}.

usage: gust_sweep_report.py [--tag S3gust]
"""
import argparse
import csv
import json
import os

import numpy as np

import postprocess as pp  # noqa: F401  (rcParams of plots.py)
import matplotlib.pyplot as plt  # noqa: E402
from campaign_metrics import log_seg, run_metrics
from diag_barrier_exit import scenario
from paths import ROOT
from ulog_tools import vec

CTRLS = ['BLF paper', 'BLF COMP=0', 'PX4 default', 'PX4 tuned']
LABEL = {'BLF paper': 'Proposed (BLF)', 'BLF COMP=0': 'Proposed, no compensation', 'PX4 default': 'PX4 (default)',
         'PX4 tuned': 'PX4 (tuned)'}
# same styles as final_figures_v3.py (+ PX4 default)
STYLE = {'BLF paper': dict(color='k', ls=':', marker='o'), 'BLF COMP=0': dict(color='g', ls='--', marker='s'),
         'PX4 default': dict(color=(0.49, 0.18, 0.56), ls='-.', marker='^'), 'PX4 tuned': dict(color='r', ls='-', marker='v')}
WINDS = [('6 m/s + gusts +-3', 6.0, 3.0), ('6 m/s + gusts +-6', 6.0, 6.0), ('6 m/s + gusts +-9', 6.0, 9.0),
         ('9 m/s + gusts +-6', 9.0, 6.0)]
CASES = ['hover', 'helix']
LPB = [0.15, 1.746, 1.746]
LP_PAPER = 0.097


def extra(log, seg):
    S, _ = scenario(log, seg)
    t = S['t_scen']
    w = (t >= 0) & (t <= 6.0)
    n = np.linalg.norm(vec(S, 'e_p')[w], axis=1)
    n1 = n[t[w] > 1.0]
    tilt = np.degrees(np.arccos(np.clip(np.cos(S['theta[0]']) * np.cos(S['theta[1]']), -1, 1)))
    return dict(max_ep=float(n.max()) if w.any() else np.nan, max_ep1s=float(n1.max()) if len(n1) else np.nan, max_tilt=float(tilt[t >= 0].max()) if (t >= 0).any() else np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='S3gust')
    a = ap.parse_args()
    D = json.load(open(os.path.join(ROOT, 'results', f'{a.tag}_runs.json')))
    out = os.path.join(ROOT, 'results', 'gust_sweep')
    os.makedirs(out, exist_ok=True)
    per = {}
    for r in D['rows']:
        log, seg = log_seg(r)
        m = run_metrics(log, seg, lp=LPB)
        m.update(extra(log, seg))
        per.setdefault((r['controller'], r['case'], r['wind']), []).append(m)

    rows, md = [], []
    md.append(f'# Gust-intensity sweep ({a.tag}): hover and helix, wind toward +y, 3 repetitions, no gain retuned\n')
    md.append('PX4 default: factory gains of the x500 (airframe 4062 sets none) except MPC_Z_VEL_MAX_DN = 3 m/s '
              '(default 1.5 m/s, below the descent of the helix). PX4 tuned: results/px4_tuned.json + MPC_Z_VEL_MAX_DN 3.\n')
    md.append('RMS |e_p| over (1, 6] s: median [min, max] of 3 runs; max ‖e_p‖ over [0, 6] s and over (1, 6] s: median (max) (for the '
              'helix the max over [0, 6] s is the initial offset of 0.6 m between the hover point and the start of the helix reference). max|e_p1| against the paper bound '
              '0.097 m: median (max) and runs above it. Loss: bound ratio > 5 w.r.t. the paper bounds ([0, 6] s or whole '
              'segment). Saturation: share of [0, 6] s with actuator (torque) saturation, max of 3 runs. Tilt: max over the '
              'segment.\n')
    for case in CASES:
        md.append(f'\n## {case}\n')
        md.append('| wind | controller | RMS [mm] | max ‖e_p‖ [0, 6] s [mm] | max ‖e_p‖ (1, 6] s [mm] | max\\|e_p1\\| [m] | runs > 0.097 | losses | sat act (tq) [%] | max tilt [deg] |')
        md.append('|---|---|---|---|---|---|---|---|---|---|')
        for wl, _, _ in WINDS:
            for c in CTRLS:
                ms = per.get((c, case, wl), [])
                if not ms:
                    continue
                ok = [m for m in ms if m.get('ok')]
                g = lambda k: np.array([m[k] for m in ok], float)
                rms, mx, mx1, e1 = g('rms_ep') * 1e3, g('max_ep') * 1e3, g('max_ep1s') * 1e3, g('max_ep1')
                lost = int(sum(m.get('lost', 1) for m in ms))
                row = dict(case=case, wind=wl, controller=c, n=len(ms), lost=lost,
                           rms_med=np.median(rms), rms_min=rms.min(), rms_max=rms.max(),
                           maxep_med=np.median(mx), maxep_max=mx.max(), maxep1s_med=np.median(mx1), maxep1s_max=mx1.max(), ep1_med=np.median(e1), ep1_max=e1.max(),
                           ep1_over=int(np.sum(e1 > LP_PAPER)), sat_act=100 * g('sat_act').max(), sat_tq=100 * g('sat_tq').max(),
                           tilt_max=g('max_tilt').max(), worst_med=np.median(g('worst')))
                rows.append(row)
                md.append(f"| {wl.replace('+-', '±')} | {LABEL[c]} | {row['rms_med']:.0f} [{row['rms_min']:.0f}, {row['rms_max']:.0f}] | "
                          f"{row['maxep_med']:.0f} ({row['maxep_max']:.0f}) | {row['maxep1s_med']:.0f} ({row['maxep1s_max']:.0f}) | {row['ep1_med']:.3f} ({row['ep1_max']:.3f}) | "
                          f"{row['ep1_over']}/{len(ok)} | {lost}/{len(ms)} | {row['sat_act']:.1f} ({row['sat_tq']:.1f}) | {row['tilt_max']:.0f} |")
    with open(os.path.join(out, 'gust_sweep_table.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    # most intense profile without any loss, per case (order of the sweep: +-3, +-6, +-9 with 6 m/s; 9 m/s + +-6 is the
    # extra point with the same peak as 6 m/s + +-9 and a higher mean)
    choice = {}
    for case in CASES:
        ok = [wl for wl, _, _ in WINDS[:3] if all(r['lost'] == 0 for r in rows if r['case'] == case and r['wind'] == wl)]
        pick = ok[-1] if ok else None
        wl9 = WINDS[3][0]
        choice[case] = dict(wind=pick, wspd=[w for w in WINDS if w[0] == pick][0][1] if pick else None,
                            gamp=[w for w in WINDS if w[0] == pick][0][2] if pick else None,
                            no_loss=ok, extra_9ms_no_loss=all(r['lost'] == 0 for r in rows if r['case'] == case and r['wind'] == wl9))
    json.dump(choice, open(os.path.join(out, 'gust_sweep_choice.json'), 'w'), indent=1)
    md.append('\n## Video intensity (most intense 6 m/s profile with no loss for any controller)\n')
    for case, ch in choice.items():
        md.append(f"- {case}: {ch['wind']} (no loss: {', '.join(ch['no_loss'])}; 9 m/s + ±6 without loss: {ch['extra_9ms_no_loss']})")
    open(os.path.join(out, 'gust_sweep_table.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md))

    # figure: RMS vs gust amplitude (6 m/s mean); 9 m/s + +-6 as hollow markers at A = 6
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.9))
    for j, case in enumerate(CASES):
        a = ax[j]
        for k, c in enumerate(CTRLS):
            st = STYLE[c]
            dx = (k - 1.5) * 0.12
            R = [next((r for r in rows if r['case'] == case and r['wind'] == wl and r['controller'] == c), None) for wl, _, _ in WINDS]
            A = np.array([g for _, _, g in WINDS[:3]], float)
            med = np.array([r['rms_med'] if r else np.nan for r in R[:3]])
            lo = np.array([r['rms_min'] if r else np.nan for r in R[:3]])
            hi = np.array([r['rms_max'] if r else np.nan for r in R[:3]])
            a.errorbar(A + dx, med, yerr=[med - lo, hi - med], color=st['color'], ls=st['ls'], marker=st['marker'], ms=4,
                       lw=1.0, capsize=2, label=LABEL[c])
            for i, r in enumerate(R[:3]):
                if r and r['lost']:
                    a.plot(A[i] + dx, med[i], 'x', color='r', ms=9, mew=1.5)
            if R[3]:
                a.errorbar(6.0 + dx, R[3]['rms_med'], yerr=[[R[3]['rms_med'] - R[3]['rms_min']], [R[3]['rms_max'] - R[3]['rms_med']]],
                           color=st['color'], marker=st['marker'], mfc='w', ms=5, lw=1.0, capsize=2, ls='none')
        a.set_yscale('log')
        lo, hi = a.get_ylim()
        tk = [v for v in (5, 10, 20, 50, 100, 200, 500, 1000) if lo <= v <= hi]
        a.set_yticks(tk)
        a.set_yticklabels([f'${v}$' for v in tk])
        a.yaxis.set_minor_formatter(plt.NullFormatter())
        a.grid(True, which='both', ls=':', alpha=0.6)
        a.set_xticks([3, 6, 9])
        a.set_xticklabels([r'$\pm 3$', r'$\pm 6$', r'$\pm 9$'])
        a.set_xlim(1.8, 10.2)
        a.set_xlabel(r'gust amplitude $[\mathrm{m/s}]$')
        a.set_ylabel(r'RMS $\|e_p\|\,[\mathrm{mm}]$')
        a.set_title(f'{case}, mean wind 6 m/s + gusts', fontsize=9)
    h, l = ax[0].get_legend_handles_labels()
    h.append(plt.Line2D([], [], color='k', marker='o', mfc='w', ls='none', ms=5))
    l.append('mean wind 9 m/s')
    fig.legend(h, l, loc='lower center', ncol=5, fontsize=7, handlelength=2.2)
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    o3 = os.path.join(ROOT, 'results', 'paper_figures', 'final_v3', 'S3')
    os.makedirs(o3, exist_ok=True)
    fig.savefig(os.path.join(o3, 'rms_vs_gust.pdf'))
    fig.savefig(os.path.join(o3, 'rms_vs_gust.png'), dpi=200)
    print('written', os.path.join(o3, 'rms_vs_gust.pdf'))


if __name__ == '__main__':
    main()
