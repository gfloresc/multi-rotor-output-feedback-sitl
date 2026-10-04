#!/usr/bin/env python3
"""Final figures of S1/S2 in the plotting style of the paper's Python simulation (PDF and PNG) and the
LaTeX table, from the median run (RMS |e_p|, t > 1 s) of every controller.

  errors_scale{0.30,1.00}     e_p, e_v, e_Theta with the bounds (3x3): BLF (paper) vs PX4 tuned
  helix3d                     3D helix, BLF (paper) vs PX4 tuned, scales 0.3 and 1.0
  disturbances_BLF_scale1.00  Dv, DU (injected) vs Dv_hat, DU_hat of the BLF (paper), scale 1.0
  thrust_torque_scale1.00     T and tau of the BLF (paper) and PX4 tuned, scale 1.0, saturation intervals shaded
  table_S1_S2.tex             RMS |e_p|, worst bound ratio per state, actuator saturation (4 controllers, 2 scales)

usage: paper_figures.py [--out results/paper_figures]
"""
import argparse
import json
import os

import numpy as np

import postprocess as pp    # rcParams of plots.py, scenario(), save()
import matplotlib.pyplot as plt  # noqa: E402
import s1_metrics
from paths import ROOT
from ulog_tools import vec

LP, MV, LT = pp.LP, pp.MV, pp.LT
LP_REF = None                                          # x bound of the paper drawn as a reference when LP[0] differs
ST, RF = pp.ST, pp.RF                                  # state (black dotted), reference/bound (blue dash-dot)
PX = dict(color='r', ls='-', lw=0.9)                   # second controller (PX4 tuned)
AP = dict(color='0.45', ls='-', lw=0.8)                # applied (allocated) thrust/torque
SUMMARY = {
    ('BLF', 's'): 'results/S1_tw35_final_scale{s}_summary.json', ('BLF_C0', 's'): 'results/S1_tw35_final_scale{s}_summary.json',
    ('PX4F', 's'): 'results/S2_px4_factory_scale{s}_summary.json', ('PX4T', 's'): 'results/S2_px4_tuned_scale{s}_summary.json'}
VARIANT = {'BLF': '11', 'BLF_C0': '01', 'PX4F': '11', 'PX4T': '11'}
LABEL = {'BLF': 'BLF (paper)', 'BLF_C0': r'BLF, COMP$=0$', 'PX4F': r'PX4 factory', 'PX4T': 'PX4 tuned'}
TQMAX = np.array([8.7176, 8.7176, 1.1337])
FMAX = 70.854


def save(fig, out, name):
    """PDF and PNG (dpi 200 as plots.py)."""
    os.makedirs(out, exist_ok=True)
    fig.savefig(os.path.join(out, name + '.pdf'))
    fig.savefig(os.path.join(out, name + '.png'), dpi=200)
    plt.close(fig)


def runs(ctrl, scale):
    S = json.load(open(os.path.join(ROOT, SUMMARY[(ctrl, 's')].format(s=scale))))
    v = [x for x in S['variants'] if x['variant'] == VARIANT[ctrl]][0]
    return [m for m in v['metrics'] if m.get('ok') and 'log' in m]


def median_segment(ctrl, scale):
    ms = runs(ctrl, scale)
    m = ms[int(np.argsort([x['rms_ep'] for x in ms])[len(ms) // 2])]
    log = m['log'].split('@')[0]
    b, P = pp.scenario(log if os.path.isabs(log) else os.path.join(ROOT, log), seg=m['seg'])
    return b, P, m


def errors(scale, out):
    (bb, _, mb), (bp, _, mp) = median_segment('BLF', scale), median_segment('PX4T', scale)
    fig, ax = plt.subplots(3, 3, figsize=(7.2, 5.2), sharex=True)
    data = [('e_p', LP, r'e^p_%d\,[\mathrm{m}]'), ('e_v', MV, r'e^v_%d\,[\mathrm{m/s}]'), ('e_theta', LT, r'e^\Theta_%d\,[\mathrm{rad}]')]
    for j, (f, B, lab) in enumerate(data):
        Eb, Ep = vec(bb, f), vec(bp, f)
        for i in range(3):
            a = ax[i, j]
            a.plot(bb['t_scen'], Eb[:, i], **ST, label='BLF (paper)')
            a.plot(bp['t_scen'], Ep[:, i], **PX, label='PX4 tuned')
            a.axhline(B[i], **RF, label='Bound')
            a.axhline(-B[i], **RF)
            if j == 0 and i == 0 and LP_REF is not None and abs(LP_REF - B[0]) > 1e-6:
                a.axhline(LP_REF, color='0.45', ls=':', lw=0.9, label='Paper bound')
                a.axhline(-LP_REF, color='0.45', ls=':', lw=0.9)
            a.set_ylabel('$' + lab % (i + 1) + '$')
            a.set_xlim(0.0, 6.0)
            yl = 1.3 * max(B[i], np.max(np.abs(Eb[:, i])), np.max(np.abs(Ep[:, i])))
            a.set_ylim(-yl, yl)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(loc='lower right', fontsize=6)
    fig.tight_layout()
    save(fig, out, f'errors_scale{scale}')
    return mb, mp


def helix3d(out):
    fig = plt.figure(figsize=(7.2, 3.4))
    for n, scale in enumerate(['0.30', '1.00']):
        a = fig.add_subplot(1, 2, n + 1, projection='3d')
        for k, ctrl in enumerate(['BLF', 'PX4T']):
            b, _, m = median_segment(ctrl, scale)
            pd, p = vec(b, 'p_d'), vec(b, 'p_meas')
            p0 = pd[0].copy()     # every scenario starts at its own hover point
            pd, p = pd - p0, p - p0
            if k == 0:
                a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **RF, label=r'$p^d$')
            a.plot(p[:, 0], p[:, 1], -p[:, 2], **(ST if ctrl == 'BLF' else PX), label=LABEL[ctrl])
        a.set_xlabel(r'$x\,[\mathrm{m}]$')
        a.set_ylabel(r'$y\,[\mathrm{m}]$')
        a.set_zlabel(r'$-z\,[\mathrm{m}]$')
        a.set_title(u'scale %.1f' % float(scale))
        a.legend(fontsize=6)
        a.set_box_aspect(None, zoom=0.86)   # room for the z label
    fig.subplots_adjust(left=0.0, right=0.97, bottom=0.02, top=0.91, wspace=0.05)
    save(fig, out, 'helix3d')


def disturbances(out):
    b, _, m = median_segment('BLF', '1.00')
    t = b['t_scen']
    fig, ax = plt.subplots(3, 2, figsize=(7.2, 5.2), sharex=True)
    for i in range(3):
        for j, (true, est, sym) in enumerate([('dv_true', 'dv_hat', r'\Delta^v'), ('du_true', 'du_hat', r'\Delta^\Upsilon')]):
            a = ax[i, j]
            D, Dh = vec(b, true)[:, i], vec(b, est)[:, i]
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
    """Shade the intervals where sat is true."""
    if not sat.any():
        return
    edges = np.diff(np.r_[0, sat.astype(int), 0])
    starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0] - 1
    for s0, s1 in zip(starts, ends):
        a.axvspan(t[s0], t[min(s1, len(t) - 1)], color='0.85', lw=0)


def thrust_torque(out):
    fig, ax = plt.subplots(4, 2, figsize=(7.2, 6.0), sharex=True)
    for j, ctrl in enumerate(['BLF', 'PX4T']):
        b, P, m = median_segment(ctrl, '1.00')
        t = b['t_scen']
        sat = (b['sat_flags'].astype(np.int64) & s1_metrics.SAT_ACT) != 0
        T, Ta = b['thrust'], b['thrust_applied']
        tau, taua = vec(b, 'tau'), vec(b, 'tau_applied')
        sigs = [(T, Ta, r'T\,[\mathrm{N}]', (0.0, FMAX))] + [(tau[:, i], taua[:, i], r'\tau_%d\,[\mathrm{N\,m}]' % (i + 1), (-TQMAX[i], TQMAX[i])) for i in range(3)]
        for i, (cmd, app, lab, lim) in enumerate(sigs):
            a = ax[i, j]
            shade(a, t, sat)
            a.plot(t, cmd, **(ST if ctrl == 'BLF' else PX), label='comandado')
            a.plot(t, app, **AP, label='asignado')
            a.axhline(lim[0], **RF, label=r'Limit')
            a.axhline(lim[1], **RF)
            a.set_ylabel('$' + lab + '$')
            a.set_xlim(0.0, 6.0)
            if i > 0:
                yl = 1.15 * max(np.max(np.abs(cmd)), lim[1])
                a.set_ylim(-yl, yl)
        ax[0, j].set_title(LABEL[ctrl] + r' (shaded: saturation)', fontsize=8)
        ax[3, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(fontsize=6, loc='upper right')
    fig.tight_layout()
    save(fig, out, 'thrust_torque_scale1.00')


def latex_table(out):
    lines = [r'\begin{tabular}{llrrrrr}', r'\toprule',
             r'Scale & Controller & RMS $\|e_p\|$ [mm] & $\max_i |e_{p,i}|/l_{p,i}$ & $\max_i |e_{v,i}|/m_{v,i}$ '
             r'& $\max_i |e_{\Theta,i}|/l_{\Theta,i}$ & Saturation [\%] \\', r'\midrule']
    for scale in ['1.00', '0.30']:
        for ctrl in ['BLF', 'BLF_C0', 'PX4F', 'PX4T']:
            ms = runs(ctrl, scale)
            rms = np.array([m['rms_ep'] for m in ms]) * 1e3
            rp = np.array([max(m['r_ep']) for m in ms])
            rv = np.array([max(m['r_ev']) for m in ms])
            rt = np.array([max(m['r_eT']) for m in ms])
            sat = np.array([m['sat_act'] for m in ms]) * 100
            fmt = lambda x: (r'\textbf{%.2f}' if np.max(x) > 1.0 else '%.2f') % np.median(x) + ' (%.2f)' % np.max(x)
            lab = {'BLF': 'BLF (paper)', 'BLF_C0': r'BLF, COMP$=0$', 'PX4F': r"PX4 factory", 'PX4T': 'PX4 tuned'}[ctrl]
            lines.append(f'{float(scale):.1f} & {lab} & {np.median(rms):.0f} [{rms.min():.0f}, {rms.max():.0f}] & {fmt(rp)} & {fmt(rv)} & {fmt(rt)} '
                         f'& {np.median(sat):.0f} \\\\')
        lines.append(r'\midrule' if scale == '1.00' else r'\bottomrule')
    lines.append(r'\end{tabular}')
    lines.insert(0, '% S1 (blf_control) vs S2 (PX4 cascade), x500 with thrust-to-weight 3.5 and mocap-like EKF2 (PX4 SITL,\n'
                    '% Gazebo). 3 repeats: median [min, max] of RMS |e_p| (t > 1 s); bound ratios: median (maximum) over the\n'
                    '% repeats of max over the axes, bold when the maximum exceeds 1; actuator/allocator saturation: median time\n'
                    '% fraction. Generated by scripts/paper_figures.py.')
    path = os.path.join(out, 'table_S1_S2.tex')
    open(path, 'w').write('\n'.join(lines) + '\n')
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_figures'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for s in ['0.30', '1.00']:
        errors(s, a.out)
    helix3d(a.out)
    disturbances(a.out)
    thrust_torque(a.out)
    latex_table(a.out)
    for f in sorted(os.listdir(a.out)):
        print(os.path.join(a.out, f))


if __name__ == '__main__':
    main()
