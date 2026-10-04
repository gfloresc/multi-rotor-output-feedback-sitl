#!/usr/bin/env python3
"""Figures and metrics of the S1 flights of blf_control (spec Sec. 8 and 10).

Plotting style of the paper's Python simulation: Computer Modern fonts, full box, state black dotted,
reference/bounds blue dash-dot, boxed legends; PDF (and PNG previews).

usage:
  postprocess.py --run LABEL=log.ulg [--run ...] [--out results] [--tag S1_scale1.0]

For every run: figures errors (e_p, e_v, e_Theta with bounds, 3x3), control (u, T, tau),
disturbances (Dv, DU vs estimates), observers (v_hat vs EKF velocity, Upsilon_hat vs Euler
rates from the gyro); one 3D helix figure with all runs; metrics.csv and metrics_table.tex.
"""
import argparse
import csv
import json
import os

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

import s1_metrics  # noqa: E402
from ulog_tools import load, vec  # noqa: E402

LP = np.array([0.097, 1.746, 1.746])
MV = np.array([0.485, 1.455, 1.164])
LT = np.array([1.4, 1.4, 2.1])
plt.rcParams.update({'text.usetex': False, 'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                     'axes.formatter.use_mathtext': True, 'axes.unicode_minus': False, 'font.size': 9,
                     'axes.linewidth': 0.8, 'axes.grid': True, 'grid.linestyle': ':', 'grid.alpha': 0.6,
                     'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True, 'ytick.right': True,
                     'legend.frameon': True, 'legend.fancybox': False, 'legend.edgecolor': 'k',
                     'legend.framealpha': 1.0, 'lines.linewidth': 1.2})
ST = dict(color='k', ls=':', lw=1.4)          # state
RF = dict(color='b', ls='-.', lw=1.1)         # reference / bound
ES = dict(color='r', ls='-', lw=0.9)          # estimate (third line when needed)


def scenario(path, T1=6.0, t_after=0.0, seg=0):
    """blf_debug samples of scenario segment `seg` of the log, t in [0, T1 + t_after]."""
    d = load(path, ['blf_debug'])
    b = d['blf_debug']
    ts = b['t_scen']
    st = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    if len(st) <= seg:
        raise RuntimeError(f'{path}: no scenario {seg}')
    i = np.arange(st[seg], st[seg + 1] if seg + 1 < len(st) else len(ts))
    i = i[(ts[i] >= 0) & (ts[i] <= T1 + t_after)]
    return {k: v[i] for k, v in b.items() if isinstance(v, np.ndarray) and len(v) == len(ts)}, d['_params']


def save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    fig.savefig(os.path.join(out, name + '.pdf'))
    fig.savefig(os.path.join(out, name + '.png'), dpi=110)
    plt.close(fig)


def fig_errors(b, out, name):
    t = b['t_scen']
    fig, ax = plt.subplots(3, 3, figsize=(7.2, 5.2), sharex=True)
    data = [(vec(b, 'e_p'), LP, r'e^p_%d\,[\mathrm{m}]'), (vec(b, 'e_v'), MV, r'e^v_%d\,[\mathrm{m/s}]'),
            (vec(b, 'e_theta'), LT, r'e^\Theta_%d\,[\mathrm{rad}]')]
    for j, (E, B, lab) in enumerate(data):
        for i in range(3):
            a = ax[i, j]
            a.plot(t, E[:, i], **ST, label='error')
            a.plot(t, B[i] * np.ones_like(t), **RF, label='bound')
            a.plot(t, -B[i] * np.ones_like(t), **RF)
            a.set_ylabel('$' + lab % (i + 1) + '$')
            a.set_xlim(t[0], t[-1])
            yl = 1.3 * max(B[i], np.nanmax(np.abs(E[:, i])))
            a.set_ylim(-yl, yl)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(loc='lower right', fontsize=7)
    fig.tight_layout()
    save(fig, out, name)


def fig_control(b, out, name):
    t = b['t_scen']
    fig, ax = plt.subplots(4, 2, figsize=(7.2, 6.0), sharex=True)
    u = vec(b, 'u')
    for i in range(3):
        ax[i, 0].plot(t, u[:, i], **ST)
        ax[i, 0].set_ylabel(r'$u_%d\,[\mathrm{m/s^2}]$' % (i + 1))
        ax[i + 1, 1].plot(t, vec(b, 'tau')[:, i], **ST, label=r'$\tau$ (command)')
        ax[i + 1, 1].plot(t, vec(b, 'tau_applied')[:, i], **RF, label='allocated')
        ax[i + 1, 1].set_ylabel(r'$\tau_%d\,[\mathrm{N\,m}]$' % (i + 1))
    ax[3, 0].plot(t, np.degrees(np.arctan2(np.hypot(u[:, 0], u[:, 1]), -u[:, 2])), **ST)
    ax[3, 0].set_ylabel(r'tilt of $u$ [deg]')
    ax[0, 1].plot(t, b['thrust'], **ST, label='$T$ (command)')
    ax[0, 1].plot(t, b['thrust_applied'], **RF, label='allocated')
    ax[0, 1].set_ylabel(r'$T\,[\mathrm{N}]$')
    ax[0, 1].legend(fontsize=7)
    ax[1, 1].legend(fontsize=7)
    for a in ax.ravel():
        a.set_xlim(t[0], t[-1])
    ax[3, 0].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[3, 1].set_xlabel(r'$t\,[\mathrm{s}]$')
    fig.tight_layout()
    save(fig, out, name)


def fig_disturbances(b, out, name):
    t = b['t_scen']
    fig, ax = plt.subplots(3, 2, figsize=(7.2, 5.2), sharex=True)
    for i in range(3):
        ax[i, 0].plot(t, vec(b, 'dv_true')[:, i], **RF, label=r'$\Delta^v$ (injected)')
        ax[i, 0].plot(t, vec(b, 'dv_hat')[:, i], **ST, label=r'$\hat\Delta^v$')
        ax[i, 0].set_ylabel(r'$\Delta^v_%d\,[\mathrm{m/s^2}]$' % (i + 1))
        ax[i, 1].plot(t, vec(b, 'du_true')[:, i], **RF, label=r'$\Delta^\Upsilon$ (injected)')
        ax[i, 1].plot(t, vec(b, 'du_hat')[:, i], **ST, label=r'$\hat\Delta^\Upsilon$')
        ax[i, 1].set_ylabel(r'$\Delta^\Upsilon_%d\,[\mathrm{rad/s^2}]$' % (i + 1))
        for j in range(2):
            ax[i, j].set_xlim(t[0], t[-1])
    ax[0, 0].legend(fontsize=7)
    ax[0, 1].legend(fontsize=7)
    ax[2, 0].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[2, 1].set_xlabel(r'$t\,[\mathrm{s}]$')
    fig.tight_layout()
    save(fig, out, name)


def fig_observers(b, out, name):
    t = b['t_scen']
    fig, ax = plt.subplots(3, 2, figsize=(7.2, 5.2), sharex=True)
    v_used = vec(b, 'e_v_hat') + vec(b, 'v_d')
    for i in range(3):
        ax[i, 0].plot(t, vec(b, 'v')[:, i], **RF, label='EKF')
        ax[i, 0].plot(t, v_used[:, i], **ST, label=r'$\hat v$')
        ax[i, 0].set_ylabel(r'$v_%d\,[\mathrm{m/s}]$' % (i + 1))
        ax[i, 1].plot(t, vec(b, 'upsilon')[:, i], **RF, label='gyro')
        ax[i, 1].plot(t, vec(b, 'upsilon_hat')[:, i], **ST, label=r'$\hat\Upsilon$')
        ax[i, 1].set_ylabel(r'$\Upsilon_%d\,[\mathrm{rad/s}]$' % (i + 1))
        for j in range(2):
            ax[i, j].set_xlim(t[0], t[-1])
    ax[0, 0].legend(fontsize=7)
    ax[0, 1].legend(fontsize=7)
    ax[2, 0].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[2, 1].set_xlabel(r'$t\,[\mathrm{s}]$')
    fig.tight_layout()
    save(fig, out, name)


def fig_helix(runs, out, name):
    n = len(runs)
    fig = plt.figure(figsize=(3.6 * min(n, 3), 3.4 * ((n + 2) // 3)))
    for k, (label, b) in enumerate(runs):
        a = fig.add_subplot((n + 2) // 3, min(n, 3), k + 1, projection='3d')
        pd, p = vec(b, 'p_d'), vec(b, 'p_meas')
        # NED -> plotted with z up
        a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **RF, label=r'$p^d$')
        a.plot(p[:, 0], p[:, 1], -p[:, 2], **ST, label=r'$p$')
        a.set_xlabel(r'$x\,[\mathrm{m}]$')
        a.set_ylabel(r'$y\,[\mathrm{m}]$')
        a.set_zlabel(r'$-z\,[\mathrm{m}]$')
        a.set_title(label.replace('_', ' '), fontsize=8)
        a.legend(fontsize=7)
    fig.tight_layout()
    save(fig, out, name)


def seg_metrics(path, seg):
    d = load(path, s1_metrics.TOPICS)
    b = d['blf_debug']
    ts = b['t_scen']
    st = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    i0 = st[seg]
    i1 = st[seg + 1] if seg + 1 < len(st) else len(ts)
    sub = {f: v[i0:i1] for f, v in b.items() if isinstance(v, np.ndarray) and len(v) == len(ts)}
    m = s1_metrics.metrics_from_debug(sub, d['_params'], gt=d.get('vehicle_local_position_groundtruth'),
                                      lpos=d.get('vehicle_local_position'),
                                      att_gt=d.get('vehicle_attitude_groundtruth'))
    m['log'] = f'{path}@{seg}'
    return m


TABLE_COLS = [('rms_ep', 'RMS $\\|e_p\\|$ [mm]', 1e3, 1), ('max_ep', 'max $\\|e_p\\|$ [mm]', 1e3, 1),
              ('gt_rms_ep', 'RMS $\\|e_p\\|$ GT [mm]', 1e3, 1), ('r_ep', '$\\max|e_p|/l_p$', 1, 2),
              ('r_ev', '$\\max|e_v|/m_v$', 1, 2), ('r_eT', '$\\max|e_\\Theta|/l_\\Theta$', 1, 2),
              ('rms_eT', 'RMS $\\|e_\\Theta\\|$ [rad]', 1, 3), ('max_T', 'max $T$ [N]', 1, 1),
              ('rms_T', 'RMS $T$ [N]', 1, 1), ('max_tau', 'max $|\\tau|$ [N m]', 1, 2),
              ('rms_tau', 'RMS $\\tau$ [N m]', 1, 2), ('sat_act', 'sat. act. [\\%]', 100, 0),
              ('sat_u', 'sat. law [\\%]', 100, 0)]


def fmt(v, scale, dec):
    if isinstance(v, list):
        return '(' + ', '.join(f'{x * scale:.{dec}f}' for x in v) + ')'
    if v is None:
        return '--'
    return f'{v * scale:.{dec}f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', action='append', required=True, help='LABEL=log.ulg')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'results'))
    ap.add_argument('--tag', default='S1')
    a = ap.parse_args()
    figdir = os.path.join(a.out, 'figures')
    rows, helix = [], []
    for r in a.run:
        label, path = r.rsplit('=', 1)
        seg = 0
        if '@' in path:
            path, seg = path.rsplit('@', 1)
            seg = int(seg)
        b, P = scenario(path, seg=seg)
        safe = label.replace(' ', '_').replace('=', '').replace(',', '_')
        fig_errors(b, figdir, f'{a.tag}_{safe}_errors')
        fig_control(b, figdir, f'{a.tag}_{safe}_control')
        fig_disturbances(b, figdir, f'{a.tag}_{safe}_disturbances')
        fig_observers(b, figdir, f'{a.tag}_{safe}_observers')
        helix.append((label, b))
        m = seg_metrics(path, seg)
        m['label'] = label
        m['tag'] = a.tag
        rows.append(m)
        print(label, s1_metrics.summary(m))
    fig_helix(helix, figdir, f'{a.tag}_helix3d')
    # metrics.csv (append) and LaTeX table for this tag
    os.makedirs(a.out, exist_ok=True)
    csv_path = os.path.join(a.out, 'metrics.csv')
    keys = ['tag', 'label', 'comp', 'of', 'scale', 'ok', 'rms_ep', 'max_ep', 'max_ep_all', 'gt_rms_ep', 'gt_max_ep',
            'r_ep', 'r_ev', 'r_eT', 'r_max', 'rms_eT', 'max_T', 'rms_T', 'max_tau', 'rms_tau', 'tv_tau', 'sat_u',
            'sat_clamp', 'sat_act', 'sat_any', 'nan', 'J', 'log']
    old = []
    if os.path.exists(csv_path):
        with open(csv_path) as f:
            old = [row for row in csv.DictReader(f) if row['tag'] != a.tag]
    with open(csv_path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for row in old:
            w.writerow({k: row.get(k, '') for k in keys})
        for m in rows:
            w.writerow({k: json.dumps(m.get(k)) if isinstance(m.get(k), list) else m.get(k, '') for k in keys})
    tex = os.path.join(a.out, f'metrics_table_{a.tag}.tex')
    with open(tex, 'w') as f:
        f.write('% ' + a.tag + ': metrics over t in [0, 6] s (RMS/max |e_p| for t > 1 s)\n')
        f.write('\\begin{tabular}{l' + 'c' * len(rows) + '}\n\\hline\n')
        f.write(' & ' + ' & '.join(m['label'].replace('_', ' ') for m in rows) + ' \\\\\n\\hline\n')
        for key, name, sc, dec in TABLE_COLS:
            f.write(name + ' & ' + ' & '.join(fmt(m.get(key), sc, dec) for m in rows) + ' \\\\\n')
        f.write('\\hline\n\\end{tabular}\n')
    print('figures in', figdir, '; metrics', csv_path, tex)


if __name__ == '__main__':
    main()
