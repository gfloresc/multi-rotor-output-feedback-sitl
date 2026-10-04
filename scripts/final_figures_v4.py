#!/usr/bin/env python3
"""Paper figures of the base configuration v2 (l_p1 = 0.15 m, k2 = 0.58, sigma2 = 1.37), final_v4 = final_v3 with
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

usage: final_figures_v4.py [--lp1 0.15] [--suffix 2] [--out results/paper_figures/final_v4]
"""
import argparse
import json
import os
from itertools import product

import numpy as np

import postprocess as pp   # rcParams of plots.py, scenario()
import matplotlib.pyplot as plt  # noqa: E402
import s1_metrics
from paths import ROOT
from ulog_tools import load, vec

ST, RF = pp.ST, pp.RF
PX = dict(color='r', ls='-', lw=0.9)
C0 = dict(color='g', ls='--', lw=1.0)
AP = dict(color='0.45', ls='-', lw=0.8)
PAPER = dict(color='0.45', ls=':', lw=0.9)
PXD = dict(color=(0.49, 0.18, 0.56), ls='-.', lw=1.0)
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
            a.axhline(B[i], **RF, label='Bound')
            a.axhline(-B[i], **RF)
            if ref_paper and j == 0 and i == 0 and abs(B[0] - LP_PAPER) > 1e-6:
                a.axhline(LP_PAPER, **PAPER, label='Paper bound')
                a.axhline(-LP_PAPER, **PAPER)
            a.set_ylabel('$' + lab % (i + 1) + '$')
            a.set_xlim(0.0, 6.0)
            yl = 1.3 * min(ymax, 4 * B[i])
            a.set_ylim(-yl, yl)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=len(l), fontsize=7, handlelength=2.4)
    fig.tight_layout(rect=(0, 0.045, 1, 1))
    save(fig, out, name)


def helix3d(panels, name, out):
    """panels: [(title, [(label, style, blf_debug)])]"""
    fig = plt.figure(figsize=(7.2, 3.7))
    for n, (title, runs) in enumerate(panels):
        a = fig.add_subplot(1, len(panels), n + 1, projection='3d')
        for k, (label, st, b) in enumerate(runs):
            d = dec(b)
            pd, p = vec(d, 'p_d'), vec(d, 'p_meas')
            p0 = pd[0].copy()
            pd, p = pd - p0, p - p0
            if k == 0:
                a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **RF, label='Reference')
            a.plot(p[:, 0], p[:, 1], -p[:, 2], **st, label=label)
        box3d(a)
        a.set_xlabel(r'$x\,[\mathrm{m}]$')
        a.set_ylabel(r'$y\,[\mathrm{m}]$')
        a.set_zlabel(r'$-z\,[\mathrm{m}]$')
        a.set_title(title, fontsize=9)
        a.set_box_aspect(None, zoom=0.86)
    h, l = a.get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=len(l), fontsize=7)
    fig.subplots_adjust(left=0.0, right=0.97, bottom=0.1, top=0.91, wspace=0.05)
    save(fig, out, name)


def disturbances(b, out):
    d = dec(b)
    t = d['t_scen']
    fig, ax = plt.subplots(3, 2, figsize=(7.2, 5.2), sharex=True)
    for i in range(3):
        for j, (true, est, sym) in enumerate([('dv_true', 'dv_hat', r'\Delta^v'), ('du_true', 'du_hat', r'\Delta^\Upsilon')]):
            a = ax[i, j]
            D, Dh = vec(d, true)[:, i], vec(d, est)[:, i]
            a.plot(t, D, **RF, label=r'$%s$' % sym)
            a.plot(t, Dh, **ST, label=r'$\hat%s$' % sym)
            a.set_ylabel(r'$%s_%d\,[%s]$' % (sym, i + 1, r'\mathrm{m/s^2}' if j == 0 else r'\mathrm{rad/s^2}'))
            a.set_xlim(0.0, 6.0)
            lo, hi = np.min(D), np.max(D)
            pad = 0.5 * (hi - lo) + 0.2
            a.set_ylim(min(lo - pad, np.percentile(Dh, 1)), max(hi + pad, np.percentile(Dh, 99)))
    ax[0, 0].legend(fontsize=7)
    ax[0, 1].legend(fontsize=7)
    for j in range(2):
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    fig.tight_layout()
    save(fig, out, 'disturbances_BLF_scale1.00')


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
        ax[0, j].set_title(label + ' (shaded: saturation)', fontsize=8)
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
            a.plot(t, acc[:, i], **RF, label=r'$F_{\mathrm{aero}}/m$')
            a.plot(t, dvh[:, i], **ST, label=r'$\hat\Delta^v$')
            if j == 0:
                a.set_ylabel(r'$\Delta^v_%d\,[\mathrm{m/s^2}]$' % (i + 1))
            a.set_xlim(0.0, 6.0)
            lo, hi = np.min(acc[:, i]), np.max(acc[:, i])
            pad = 0.5 * (hi - lo) + 0.3
            a.set_ylim(min(lo - pad, np.percentile(dvh[:, i], 1)), max(hi + pad, np.percentile(dvh[:, i], 99)))
        ax[0, j].set_title(title, fontsize=8)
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
    a.set_title(title, fontsize=9)
    a.grid(True, which='both', ls=':', alpha=0.6)
    a.set_ylim(2e-5, 2.0)
    a.legend(fontsize=7, loc='lower center', ncol=len(runs))
    fig.tight_layout()
    save(fig, out, name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lp1', type=float, default=0.15)
    ap.add_argument('--suffix', default='2')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_figures', 'final_v4'))
    a = ap.parse_args()
    out, out3 = a.out, os.path.join(a.out, 'S3')
    LPB = np.array([a.lp1, 1.746, 1.746])
    s1 = lambda sc, v: s1_entries(f'results/S1_base{a.suffix}_scale{sc}_summary.json', v)
    s2 = lambda sc, k: s1_entries(f'results/S2_base{a.suffix}_px4_{k}_scale{sc}_summary.json', '11')
    med = {sc: {'BLF paper': median_of(s1(sc, '11')), 'PX4 default': median_of(s2(sc, 'default')),
                'PX4 tuned': median_of(s2(sc, 'tuned'))} for sc in ('0.30', '1.00')}
    for sc in ('0.30', '1.00'):
        errors([(LABEL[c], STYLE[c], med[sc][c][0]) for c in S1CTRL], LPB, f'errors_scale{sc}', out)
    # alternative for the paper if the 3x3 figure is too dense: e_p and e_v only (e_Theta in the supplementary)
    errors([(LABEL[c], STYLE[c], med['1.00'][c][0]) for c in S1CTRL], LPB, 'errors_pv_scale1.00', out, cols=2)
    helix3d([(f'scale {float(sc):.1f}', [(LABEL[c], STYLE[c], med[sc][c][0]) for c in S1CTRL])
             for sc in ('0.30', '1.00')], 'helix3d', out)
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
    helix3d([('helix, 9 m/s (wind $+y$)', [(LABEL[c], STYLE[c], s3med(c, 'helix', '9 m/s')[0]) for c in S3CTRL]),
             ('helix, 6 m/s + gusts (wind $+y$)', [(LABEL[c], STYLE[c], s3med(c, 'helix', '6 m/s + gusts')[0]) for c in S3CTRL])],
            'helix3d_wind', out3)
    cols = []
    for case, w, title in [('hover', '6 m/s + gusts', 'hover, 6 m/s + gusts'), ('helix', '9 m/s', 'helix, 9 m/s'),
                           ('helix', '6 m/s + gusts', 'helix, 6 m/s + gusts')]:
        b, P, log = s3med('BLF paper', case, w)
        cols.append((title, b, P, log))
    dvhat_vs_wind(cols, out3)
    norm_log([(LABEL[c], STYLE[c], s3med(c, 'hover', '6 m/s + gusts')[0]) for c in S3CTRL],
             'hover, 6 m/s + gusts (wind $+y$)', 'hover_gusts_norm_log', out3)
    for dd in (out, out3):
        for f in sorted(os.listdir(dd)):
            if f.endswith(('.pdf', '.png')):
                print(os.path.join(dd, f))


if __name__ == '__main__':
    main()
