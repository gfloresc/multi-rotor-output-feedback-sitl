#!/usr/bin/env python3
"""Paper figures, final_v6 = final_v5 with:
  - legend names: "Design bound" (bound of the law, l_p1 = 0.15 m, paper bounds otherwise) and "Specification" (paper
    bound of e_p1, 0.097 m);
  - no overall titles with internal nomenclature (scenario names, winds): 3D panels titled with the controller only;
    multi-scenario panels tagged (a), (b), ...; suggested captions in results/paper_final/README.md;
  - disturbances split: disturbances_dv_BLF_scale1.00 (Delta^v, 3x1, paper) and disturbances_dU_BLF_scale1.00
    (Delta^Upsilon, 3x1, supplementary), curves "Injected" and "Estimate" (dvhat_vs_wind: "Applied (aerodynamic)" and
    "Estimate");
  - rms_vs_gust: hollow markers "mean wind 9 m/s, gusts +-6 m/s".

final_v5 = final_v4 with:
  - TrueType fonts in the PDFs (pdf.fonttype = ps.fonttype = 42; IEEE PDF eXpress rejects Type 3);
  - line code of every figure (rms_vs_gust included): Proposed (BLF) black dotted, PX4 (default) purple dashed,
    PX4 (tuned) red solid, Proposed, no compensation green dash-dot-dot; bounds and references blue dash-dot (the
    paper bound of e_p1 light blue with a long dash-dot), so no controller shares a line style with them;
  - 3D: one panel per controller, each with its reference (as Fig. 3 of the paper), same axes, fewer ticks:
    helix3d_scale1.00, helix3d_scale0.30 (S1), S3/helix3d_wind_9ms, S3/helix3d_wind_gusts (S3, four controllers);
  - errors_pv_scale1.00: e_p and e_v only (paper); errors_scale*.pdf with e_Theta (supplementary);
  - hover_gusts_norm_log: grid at the decades only, gust amplitude in the title;
  - S3/rms_vs_gust from results/gust_sweep/gust_sweep_table.csv (scripts/gust_sweep_report.py) with this line code.

final_v4 = final_v3 with
PX4 (default) (factory x500 gains, MPC_Z_VEL_MAX_DN 3 m/s; runs S2_base2_px4_default_*, S3base2_px4d) in every figure
that compares controllers, and one line code for all figures (as rms_vs_gust): Proposed (BLF) black dotted, Proposed,
no compensation green dashed, PX4 (default) purple dash-dot, PX4 (tuned) red solid; bounds blue dash-dot.
Controllers: S1/S2 figures Proposed (BLF), PX4 (default), PX4 (tuned); S3 figures also Proposed, no compensation.

Original description (final_v3):

  errors_scale{0.30,1.00}, helix3d, disturbances_BLF_scale1.00, thrust_torque_scale1.00          (S1/S2)
  S3/errors_hover_gusts, errors_helix_gusts, errors_helix_9ms, helix3d_wind, dvhat_vs_wind,
  S3/hover_gusts_norm_log  (||e_p|| vs t, log scale, no bounds)                                    (S3)

Same runs (median run by RMS |e_p|) and style (plots.py) as final_figures.py / final_v2, with:
  - English text;
  - data decimated to ~100 Hz for plotting (every 10th sample of the 1 kHz blf_debug; metrics unchanged), so that dotted
    traces do not render as thick bands;
  - 3D panels: white panes, full box (the 12 edges of the axes cube), dotted grid, as the 2D panels.

usage: final_figures_v6.py [--lp1 0.15] [--suffix 2] [--out results/paper_figures/final_v6]
"""
import argparse
import json
import os
from itertools import product

import numpy as np

import postprocess as pp   # rcParams of plots.py, scenario()
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402
import s1_metrics
from paths import ROOT
from ulog_tools import load, vec

plt.rcParams.update({'pdf.fonttype': 42, 'ps.fonttype': 42})      # TrueType, no Type 3 fonts
ST = dict(color='k', ls=':', lw=1.4)                                  # Proposed (BLF)
RF = dict(color='b', ls='-.', lw=1.1)                                 # bounds, references
PX = dict(color='r', ls='-', lw=0.9)                                  # PX4 (tuned)
PXD = dict(color=(0.49, 0.18, 0.56), ls='--', lw=1.0)                 # PX4 (default)
C0 = dict(color='g', ls=(0, (4, 1.5, 1, 1.5, 1, 1.5)), lw=1.0)         # Proposed, no compensation
AP = dict(color='0.45', ls='-', lw=0.8)                               # allocated thrust/torque
PAPER = dict(color=(0.45, 0.65, 1.0), ls=(0, (7, 2, 1, 2)), lw=0.9)   # paper bound of e_p1
MARK = {'BLF paper': 'o', 'BLF COMP=0': 's', 'PX4 default': '^', 'PX4 tuned': 'v'}
LABEL = {'BLF paper': 'Proposed (BLF)', 'BLF COMP=0': 'Proposed, no compensation', 'PX4 default': 'PX4 (default)',
         'PX4 tuned': 'PX4 (tuned)'}
STYLE = {'BLF paper': ST, 'BLF COMP=0': C0, 'PX4 default': PXD, 'PX4 tuned': PX}
S1CTRL = ['BLF paper', 'PX4 default', 'PX4 tuned']
S3CTRL = ['BLF paper', 'BLF COMP=0', 'PX4 default', 'PX4 tuned']
MV, LT = np.array([0.485, 1.455, 1.164]), np.array([1.4, 1.4, 2.1])
LP_PAPER = 0.097
TQMAX = np.array([8.7176, 8.7176, 1.1337])
FMAX = 70.854
DEC = 10                     # 1 kHz -> 100 Hz for plotting


def save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    fig.savefig(os.path.join(out, name + '.pdf'))
    fig.savefig(os.path.join(out, name + '.png'), dpi=200)
    plt.close(fig)


def dec(b):
    """every DEC-th sample (plotting only)"""
    return {k: v[::DEC] for k, v in b.items()}


def median_of(entries):
    ms = [m for m in entries if m.get('ok')]
    m = ms[int(np.argsort([x['rms_ep'] for x in ms])[len(ms) // 2])]
    log = m['log'].split('@')[0]
    b, P = pp.scenario(log if os.path.isabs(log) else os.path.join(ROOT, log), seg=m['seg'])
    return b, P, m


def s1_entries(path, variant):
    S = json.load(open(os.path.join(ROOT, path)))
    return [x for x in S['variants'] if x['variant'] == variant][0]['metrics']


def box3d(a):
    """MATLAB-like 3D axes: white panes, dotted grid, full box."""
    for ax in (a.xaxis, a.yaxis, a.zaxis):
        ax.set_pane_color((1, 1, 1, 1))
        ax.pane.set_edgecolor('k')
        ax._axinfo['grid'].update(color='0.6', linestyle=':', linewidth=0.6)
        ax._axinfo['tick'].update(inward_factor=0.2, outward_factor=0.0)
    x0, x1 = a.get_xlim3d()
    y0, y1 = a.get_ylim3d()
    z0, z1 = a.get_zlim3d()
    for (xa, ya, za), (xb, yb, zb) in [((x, y, z), (x2, y2, z2)) for x, y, z in product((x0, x1), (y0, y1), (z0, z1))
                                       for x2, y2, z2 in product((x0, x1), (y0, y1), (z0, z1))
                                       if (x, y, z) < (x2, y2, z2) and sum(p != q for p, q in zip((x, y, z), (x2, y2, z2))) == 1]:
        a.plot([xa, xb], [ya, yb], [za, zb], color='k', lw=0.6)
    a.set_xlim3d(x0, x1)
    a.set_ylim3d(y0, y1)
    a.set_zlim3d(z0, z1)


def errors(runs, bounds, name, out, ref_paper=True, cols=3):
    """runs: [(label, style, blf_debug)]; cols = 2: e_p and e_v only"""
    fig, ax = plt.subplots(3, cols, figsize=(7.2 if cols == 3 else 5.4, 5.2), sharex=True)
    data = [('e_p', bounds, r'e^p_%d\,[\mathrm{m}]'), ('e_v', MV, r'e^v_%d\,[\mathrm{m/s}]'), ('e_theta', LT, r'e^\Theta_%d\,[\mathrm{rad}]')][:cols]
    for j, (f, B, lab) in enumerate(data):
        for i in range(3):
            a = ax[i, j]
            ymax = B[i]
            for label, st, b in runs:
                d = dec(b)
                E = vec(d, f)[:, i]
                a.plot(d['t_scen'], E, **st, label=label)
                ymax = max(ymax, np.max(np.abs(E)))
            a.axhline(B[i], **RF, label='Design bound')
            a.axhline(-B[i], **RF)
            if ref_paper and j == 0 and i == 0 and abs(B[0] - LP_PAPER) > 1e-6:
                a.axhline(LP_PAPER, **PAPER, label='Specification')
                a.axhline(-LP_PAPER, **PAPER)
            a.set_ylabel('$' + lab % (i + 1) + '$')
            a.set_xlim(0.0, 6.0)
            yl = 1.3 * min(ymax, 4 * B[i])
            a.set_ylim(-yl, yl)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=len(l) if cols == 3 else 3, fontsize=7, handlelength=2.4)
    fig.tight_layout(rect=(0, 0.045 if cols == 3 else 0.075, 1, 1))
    save(fig, out, name)


def helix3d(runs, name, out, ncols=None, suptitle=None):
    """one 3D panel per controller, each with its reference; runs: [(label, style, blf_debug)]"""
    n = len(runs)
    ncols = ncols or n
    nrows = int(np.ceil(n / ncols))
    fig = plt.figure(figsize=(7.4 if ncols > 2 else 6.0, 2.45 * nrows + 0.3))
    data = []
    for label, st, b in runs:
        d = dec(b)
        pd, p = vec(d, 'p_d'), vec(d, 'p_meas')
        p0 = pd[0].copy()
        data.append((label, st, pd - p0, p - p0))
    allp = np.vstack([np.vstack([pd, p]) for _, _, pd, p in data])
    lo, hi = allp.min(0), allp.max(0)
    handles = {}
    for k, (label, st, pd, p) in enumerate(data):
        a = fig.add_subplot(nrows, ncols, k + 1, projection='3d')
        hr, = a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **RF, label='Reference')
        hc, = a.plot(p[:, 0], p[:, 1], -p[:, 2], **st, label=label)
        handles.setdefault('Reference', hr)
        handles[label] = hc
        a.set_xlim3d(lo[0], hi[0])
        a.set_ylim3d(lo[1], hi[1])
        a.set_zlim3d(-hi[2], -lo[2])
        for ax_ in (a.xaxis, a.yaxis):
            ax_.set_major_locator(MaxNLocator(4))
        a.zaxis.set_major_locator(MaxNLocator(3))
        a.tick_params(labelsize=7, pad=0)
        box3d(a)
        a.set_xlabel(r'$x\,[\mathrm{m}]$', fontsize=8, labelpad=-2)
        a.set_ylabel(r'$y\,[\mathrm{m}]$', fontsize=8, labelpad=2)
        a.set_zlabel(r'$-z\,[\mathrm{m}]$', fontsize=8, labelpad=-2)
        a.set_title(label, fontsize=9, pad=-2)
        a.set_box_aspect(None, zoom=0.86)
        a.patch.set_alpha(0.0)                 # transparent background: no clipping of the neighbour's z label
    fig.legend(list(handles.values()), list(handles.keys()), loc='lower center', ncol=len(handles), fontsize=7)
    fig.subplots_adjust(left=0.0, right=0.96, bottom=0.1 if nrows == 1 else 0.06, top=0.9 if nrows == 1 else 0.95,
                        wspace=0.16, hspace=0.05)
    save(fig, out, name)


def rms_vs_gust(out):
    """RMS vs gust amplitude (gust sweep, results/gust_sweep/gust_sweep_table.csv); 9 m/s + +-6 as hollow markers."""
    import csv
    rows = list(csv.DictReader(open(os.path.join(ROOT, 'results', 'gust_sweep', 'gust_sweep_table.csv'))))
    winds = [('6 m/s + gusts +-3', 3.0), ('6 m/s + gusts +-6', 6.0), ('6 m/s + gusts +-9', 9.0)]
    order = ['BLF paper', 'BLF COMP=0', 'PX4 default', 'PX4 tuned']
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.9))
    for j, case in enumerate(['hover', 'helix']):
        a = ax[j]
        get = lambda c, w: next(r for r in rows if r['case'] == case and r['controller'] == c and r['wind'] == w)
        for k, c in enumerate(order):
            st, dx = STYLE[c], (k - 1.5) * 0.12
            R = [get(c, w) for w, _ in winds]
            A = np.array([g for _, g in winds])
            med, lo, hi = (np.array([float(r[f]) for r in R]) for f in ('rms_med', 'rms_min', 'rms_max'))
            a.errorbar(A + dx, med, yerr=[med - lo, hi - med], color=st['color'], ls=st['ls'], lw=st['lw'],
                       marker=MARK[c], ms=4, capsize=2, label=LABEL[c])
            r9 = get(c, '9 m/s + gusts +-6')
            m9 = float(r9['rms_med'])
            a.errorbar(6.0 + dx, m9, yerr=[[m9 - float(r9['rms_min'])], [float(r9['rms_max']) - m9]], color=st['color'],
                       marker=MARK[c], mfc='w', ms=5, capsize=2, ls='none')
        a.set_yscale('log')
        y0, y1 = a.get_ylim()
        tk = [v for v in (5, 10, 20, 50, 100, 200, 500, 1000) if y0 <= v <= y1]
        a.set_yticks(tk)
        a.set_yticklabels([f'${v}$' for v in tk])
        a.yaxis.set_minor_formatter(plt.NullFormatter())
        a.grid(True, which='major', ls=':', alpha=0.6)
        a.set_xticks([3, 6, 9])
        a.set_xticklabels([r'$\pm 3$', r'$\pm 6$', r'$\pm 9$'])
        a.set_xlim(1.8, 10.2)
        a.set_xlabel(r'gust amplitude $[\mathrm{m/s}]$')
        a.set_ylabel(r'RMS $\|e_p\|\,[\mathrm{mm}]$')
        a.text(0.02, 0.97, f'({"ab"[j]})', transform=a.transAxes, ha='left', va='top', fontsize=9)
    h, l = ax[0].get_legend_handles_labels()
    h.append(plt.Line2D([], [], color='k', marker='o', mfc='w', ls='none', ms=5))
    l.append(r'mean wind 9 m/s, gusts $\pm 6$ m/s')
    fig.legend(h, l, loc='lower center', ncol=5, fontsize=7, handlelength=2.6)
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    save(fig, out, 'rms_vs_gust')


def disturbances(b, out):
    """Delta^v (paper) and Delta^Upsilon (supplementary), one 3x1 figure each: injected and estimated"""
    d = dec(b)
    t = d['t_scen']
    for true, est, sym, unit, name in [('dv_true', 'dv_hat', r'\Delta^v', r'\mathrm{m/s^2}', 'disturbances_dv_BLF_scale1.00'),
                                       ('du_true', 'du_hat', r'\Delta^\Upsilon', r'\mathrm{rad/s^2}', 'disturbances_dU_BLF_scale1.00')]:
        fig, ax = plt.subplots(3, 1, figsize=(3.5, 4.6), sharex=True)
        for i in range(3):
            a = ax[i]
            D, Dh = vec(d, true)[:, i], vec(d, est)[:, i]
            a.plot(t, D, **RF, label='Injected')
            a.plot(t, Dh, **ST, label='Estimate')
            a.set_ylabel(r'$%s_%d\,[%s]$' % (sym, i + 1, unit))
            a.set_xlim(0.0, 6.0)
            lo, hi = np.min(D), np.max(D)
            pad = 0.5 * (hi - lo) + 0.2
            a.set_ylim(min(lo - pad, np.percentile(Dh, 1)), max(hi + pad, np.percentile(Dh, 99)))
        ax[0].legend(fontsize=7, loc='upper right')
        ax[2].set_xlabel(r'$t\,[\mathrm{s}]$')
        fig.tight_layout()
        save(fig, out, name)


def shade(a, t, sat):
    if not sat.any():
        return
    edges = np.diff(np.r_[0, sat.astype(int), 0])
    for s0, s1 in zip(np.where(edges == 1)[0], np.where(edges == -1)[0] - 1):
        a.axvspan(t[s0], t[min(s1, len(t) - 1)], color='0.85', lw=0)


def thrust_torque(runs, out):
    fig, ax = plt.subplots(4, len(runs), figsize=(7.2 if len(runs) < 3 else 9.0, 6.0), sharex=True)
    for j, (label, st, b) in enumerate(runs):
        t = b['t_scen']
        sat = (b['sat_flags'].astype(np.int64) & s1_metrics.SAT_ACT) != 0   # full rate for the shading
        d = dec(b)
        td = d['t_scen']
        tau, taua = vec(d, 'tau'), vec(d, 'tau_applied')
        sigs = [(d['thrust'], d['thrust_applied'], r'T\,[\mathrm{N}]', (0.0, FMAX))] + \
            [(tau[:, i], taua[:, i], r'\tau_%d\,[\mathrm{N\,m}]' % (i + 1), (-TQMAX[i], TQMAX[i])) for i in range(3)]
        for i, (cmd, app, lab, lim) in enumerate(sigs):
            a = ax[i, j]
            shade(a, t, sat)
            a.plot(td, cmd, **st, label='Commanded')
            a.plot(td, app, **AP, label='Allocated')
            a.axhline(lim[0], **RF, label='Limit')
            a.axhline(lim[1], **RF)
            a.set_ylabel('$' + lab + '$')
            a.set_xlim(0.0, 6.0)
            if i > 0:
                yl = 1.15 * max(np.max(np.abs(cmd)), lim[1])
                a.set_ylim(-yl, yl)
        ax[0, j].set_title(label, fontsize=8)
        ax[3, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(fontsize=6, loc='upper right')
    fig.tight_layout()
    save(fig, out, 'thrust_torque_scale1.00')


def dvhat_vs_wind(cols, out):
    """cols: [(title, blf_debug, params, log)]"""
    fig, ax = plt.subplots(3, 3, figsize=(7.2, 5.2), sharex=True)
    for j, (title, b, P, log) in enumerate(cols):
        aero = load(log, ['blf_aero'])['blf_aero']
        d = dec(b)
        t = d['t_scen']
        acc = np.column_stack([np.interp(d['t'], aero['t'], aero[f'force_ned[{k}]']) for k in range(3)]) / P.get('BLF_MASS', 2.0643)
        dvh = vec(d, 'dv_hat')
        for i in range(3):
            a = ax[i, j]
            a.plot(t, acc[:, i], **RF, label='Applied (aerodynamic)')
            a.plot(t, dvh[:, i], **ST, label='Estimate')
            if j == 0:
                a.set_ylabel(r'$\Delta^v_%d\,[\mathrm{m/s^2}]$' % (i + 1))
            a.set_xlim(0.0, 6.0)
            lo, hi = np.min(acc[:, i]), np.max(acc[:, i])
            pad = 0.5 * (hi - lo) + 0.3
            a.set_ylim(min(lo - pad, np.percentile(dvh[:, i], 1)), max(hi + pad, np.percentile(dvh[:, i], 99)))
        ax[0, j].set_title(f'({"abc"[j]})', fontsize=8)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(fontsize=6)
    fig.tight_layout()
    save(fig, out, 'dvhat_vs_wind')


def norm_log(runs, title, name, out):
    fig, a = plt.subplots(1, 1, figsize=(7.2, 2.8))
    for label, st, b in runs:
        d = dec(b)
        n = np.linalg.norm(vec(d, 'e_p'), axis=1)
        a.semilogy(d['t_scen'], np.maximum(n, 1e-5), **st, label=label)
    a.set_xlim(0.0, 6.0)
    a.set_xlabel(r'$t\,[\mathrm{s}]$')
    a.set_ylabel(r'$\|e_p\|\,[\mathrm{m}]$')
    a.grid(True, which='major', ls=':', alpha=0.6)          # decades only
    a.set_ylim(2e-5, 2.0)
    a.legend(fontsize=7, loc='lower center', ncol=len(runs))
    fig.tight_layout()
    save(fig, out, name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lp1', type=float, default=0.15)
    ap.add_argument('--suffix', default='2')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_figures', 'final_v6'))
    a = ap.parse_args()
    out, out3 = a.out, os.path.join(a.out, 'S3')
    LPB = np.array([a.lp1, 1.746, 1.746])
    s1 = lambda sc, v: s1_entries(f'results/S1_base{a.suffix}_scale{sc}_summary.json', v)
    s2 = lambda sc, k: s1_entries(f'results/S2_base{a.suffix}_px4_{k}_scale{sc}_summary.json', '11')
    med = {sc: {'BLF paper': median_of(s1(sc, '11')), 'PX4 default': median_of(s2(sc, 'default')),
                'PX4 tuned': median_of(s2(sc, 'tuned'))} for sc in ('0.30', '1.00')}
    for sc in ('0.30', '1.00'):
        errors([(LABEL[c], STYLE[c], med[sc][c][0]) for c in S1CTRL], LPB, f'errors_scale{sc}', out)
    # paper: e_p and e_v only (e_Theta in the supplementary, errors_scale1.00)
    errors([(LABEL[c], STYLE[c], med['1.00'][c][0]) for c in S1CTRL], LPB, 'errors_pv_scale1.00', out, cols=2)
    for sc in ('1.00', '0.30'):
        helix3d([(LABEL[c], STYLE[c], med[sc][c][0]) for c in S1CTRL], f'helix3d_scale{sc}', out,
                )
    disturbances(med['1.00']['BLF paper'][0], out)
    thrust_torque([(LABEL[c], STYLE[c], med['1.00'][c][0]) for c in S1CTRL], out)
    # S3
    R = json.load(open(os.path.join(ROOT, 'results', f'S3base{a.suffix}_runs.json')))['rows'] + \
        json.load(open(os.path.join(ROOT, 'results', f'S3base{a.suffix}_px4d_runs.json')))['rows']
    grp = lambda c, case, w: [m for m in R if m['controller'] == c and m['case'] == case and m['wind'] == w]

    def s3med(c, case, w):
        b, P, m = median_of(grp(c, case, w))
        log = m['log'] if os.path.isabs(m['log']) else os.path.join(ROOT, m['log'])
        return b, P, log
    cases = [('helix', '6 m/s + gusts', 'errors_helix_gusts'), ('hover', '6 m/s + gusts', 'errors_hover_gusts'), ('helix', '9 m/s', 'errors_helix_9ms')]
    for case, w, name in cases:
        errors([(LABEL[c], STYLE[c], s3med(c, case, w)[0]) for c in S3CTRL], LPB, name, out3)
    for w, name, title in [('9 m/s', 'helix3d_wind_9ms', 'helix, wind 9 m/s ($+y$)'),
                           ('6 m/s + gusts', 'helix3d_wind_gusts', r'helix, wind 6 m/s + gusts of $\pm 3$ m/s ($+y$)')]:
        helix3d([(LABEL[c], STYLE[c], s3med(c, 'helix', w)[0]) for c in S3CTRL], name, out3, ncols=2)
    cols = []
    for case, w, title in [('hover', '6 m/s + gusts', 'hover, 6 m/s + gusts'), ('helix', '9 m/s', 'helix, 9 m/s'),
                           ('helix', '6 m/s + gusts', 'helix, 6 m/s + gusts')]:
        b, P, log = s3med('BLF paper', case, w)
        cols.append((title, b, P, log))
    dvhat_vs_wind(cols, out3)
    norm_log([(LABEL[c], STYLE[c], s3med(c, 'hover', '6 m/s + gusts')[0]) for c in S3CTRL],
             r'hover, wind 6 m/s + 1-cosine gusts of $\pm 3$ m/s ($+y$)', 'hover_gusts_norm_log', out3)
    rms_vs_gust(out3)
    for dd in (out, out3):
        for f in sorted(os.listdir(dd)):
            if f.endswith(('.pdf', '.png')):
                print(os.path.join(dd, f))


if __name__ == '__main__':
    main()
