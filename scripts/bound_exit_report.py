#!/usr/bin/env python3
"""Flights of the xi-barrier law (airframe 4063) that leave a bound: time series around the first exit.

For every ULog given (one S1 or S3 scenario per flight, blf_debug at 1 kHz), the first time in [0, 6] s at which a
ratio |e_p|/lp, |e_v|/mv, |xi_hat|/b or |e_Theta|/lT exceeds 1, and a figure over [t* - 1 s, t* + 1 s] with
  (a) |xi_hat_i| / b_i (and |e_v_i| / mv_i dashed),
  (b) thrust: commanded T = m |u| and applied thrust, with T_max and the floor m BLF_U3_MIN,
  (c) torque saturation: normalized torque setpoints of roll, pitch and yaw, with the time where the allocator could
      not produce the torque setpoint (shaded) and where u_3 sits on its limit (dark band),
  (d) disturbance estimation errors |Dv_i - Dv_hat_i| (m/s^2) and |DU_i - DU_hat_i| / 10 (rad/s^2, dashed).
Output: results/journal_figures/bound_exits/<name>.{pdf,png} and a table of the state at t* (stdout, --md file).

usage: bound_exit_report.py <ulog> [<ulog> ...] [--names n1,n2,...] [--md out.md]
"""
import argparse
import os

import numpy as np

import paper_figures as pf  # noqa: F401  (plots.py style)
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from ulog_tools import load, vec

OUT = os.path.join(ROOT, 'results', 'journal_figures', 'bound_exits')
BIT = dict(U3=15, TILT=16, TMAX=17, TQ_R=19, TQ_P=20, TQ_Y=21, ALLOC_TAU=22, ALLOC_THR=23)
AX = 'xyz'


def bounds(P):
    g = lambda n: np.array([P[f'BLF_{n}_{a}'] for a in 'XYZ'], float)
    return dict(e_p=g('LP'), e_v=g('MV'), xi=g('B'), e_T=np.array([P['BLF_LT_R'], P['BLF_LT_P'], P['BLF_LT_Y']], float))


def first_exit(t, R):
    w = (t >= 0) & (t <= 6)
    ex = [(float(t[w][np.where(np.abs(x[w, i]) > 1)[0][0]]), f'{k}_{AX[i]}') for k, x in R.items() for i in range(3)
          if (np.abs(x[w, i]) > 1).any()]
    return min(ex) if ex else (None, None)


def analyze(log, name):
    d = load(log, ['blf_debug'])
    b, P = d['blf_debug'], d['_params']
    t = b['t_scen'].astype(float)
    B = bounds(P)
    R = dict(e_p=vec(b, 'e_p') / B['e_p'], e_v=vec(b, 'e_v') / B['e_v'], xi=vec(b, 'xi_hat') / B['xi'],
             e_T=vec(b, 'e_theta') / B['e_T'])
    t0, which = first_exit(t, R)
    if t0 is None:
        print(f'{name}: no bound exit in [0, 6] s')
        return None
    m = float(P['BLF_MASS']) if 'BLF_MASS' in P else float(np.median(b['thrust'][t < 0]) / 9.80665)
    w = (t >= t0 - 1.0) & (t <= t0 + 1.0)
    tt = t[w] - t0
    sf = b['sat_flags'][w].astype(np.int64)
    bit = lambda k: ((sf >> BIT[k]) & 1).astype(bool)
    dv = np.abs(vec(b, 'dv_true') - vec(b, 'dv_hat'))[w]
    du = np.abs(vec(b, 'du_true') - vec(b, 'du_hat'))[w]
    tq = vec(b, 'torque_norm')[w]

    fig, ax = plt.subplots(4, 1, figsize=(7.0, 8.4), sharex=True, layout='constrained')
    col = ('tab:blue', 'tab:orange', 'tab:green')
    a = ax[0]
    for i in range(3):
        a.plot(tt, np.abs(R['xi'][w, i]), color=col[i], lw=1.1, label=rf'$|\hat\xi_{i + 1}|/b_{i + 1}$')
        a.plot(tt, np.abs(R['e_v'][w, i]), color=col[i], lw=0.8, ls='--', label=rf'$|e^v_{i + 1}|/m^v_{i + 1}$')
    a.axhline(1.0, color='r', lw=0.8)
    a.set_ylabel('bound ratio')
    a.legend(ncol=3, fontsize=7, loc='upper left')
    a = ax[1]
    a.plot(tt, b['thrust'][w], 'k', lw=1.1, label=r'$T = m\|u\|$')
    a.plot(tt, b['thrust_applied'][w], color='tab:red', lw=0.9, ls='--', label='applied')
    a.axhline(float(P['BLF_T_MAX']), color='0.4', lw=0.8, ls=':', label=r'$T_{\max}$')
    a.axhline(m * float(P['BLF_U3_MIN']), color='0.4', lw=0.8, ls='-.', label=r'$m\,u_{3,\min}$')
    a.set_ylabel(r'$T$ [N]')
    a.legend(ncol=4, fontsize=7, loc='upper left')
    a = ax[2]
    for i, lab in enumerate(('roll', 'pitch', 'yaw')):
        a.plot(tt, tq[:, i], color=col[i], lw=1.0, label=lab)
    for mask, c, al in ((bit('ALLOC_TAU'), 'tab:red', 0.12), (bit('U3'), 'k', 0.25)):
        a.fill_between(tt, -1.05, 1.05, where=mask, color=c, alpha=al, lw=0, step='mid')
    a.set_ylim(-1.1, 1.1)
    a.set_ylabel('normalized torque')
    a.legend(ncol=3, fontsize=7, loc='upper left', title=r'shaded: allocator torque saturation; dark: $u_3$ on its limit',
             title_fontsize=7)
    a = ax[3]
    for i in range(3):
        a.plot(tt, dv[:, i], color=col[i], lw=1.0, label=rf'$|\Delta^v_{i + 1}-\hat\Delta^v_{i + 1}|$')
        a.plot(tt, du[:, i] / 10, color=col[i], lw=0.8, ls='--', label=rf'$|\Delta^\Upsilon_{i + 1}-\hat\Delta^\Upsilon_{i + 1}|/10$')
    a.set_ylabel(r'[m/s$^2$], [rad/s$^2$]/10')
    a.set_xlabel(rf'$t - t^*$ [s]   ($t^* = {t0:.2f}$ s, first exit: {which.replace("_", " ")})')
    a.legend(ncol=3, fontsize=7, loc='upper left')
    fig.suptitle(name.replace('_', ' '), fontsize=9)
    os.makedirs(OUT, exist_ok=True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(OUT, f'{name}.{ext}'), dpi=160)
    plt.close(fig)

    pre = (tt >= -0.5) & (tt <= 0)
    j = int(np.argmin(np.abs(tt)))
    row = dict(name=name, t=t0, which=which,
               peak={k: float(np.abs(R[k][(t >= 0) & (t <= 6)]).max()) for k in R},
               T=float(b['thrust'][w][j]), u3_share=float(np.mean(bit('U3')[pre])),
               tq_share=float(np.mean((bit('TQ_R') | bit('TQ_P') | bit('TQ_Y') | bit('ALLOC_TAU'))[pre])),
               dv_err=dv[pre].max(0), du_err=du[pre].max(0))
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('--names', default='')
    ap.add_argument('--md', default='')
    a = ap.parse_args()
    names = a.names.split(',') if a.names else [os.path.splitext(os.path.basename(f))[0] for f in a.logs]
    rows = [r for r in (analyze(f, n) for f, n in zip(a.logs, names)) if r]
    lines = ['| flight | first exit | t* [s] | peak xi/b | peak e_v/mv | peak e_p/lp | T at t* [N] | u3 on limit | '
             'torque sat. | max abs(Dv - Dv_hat) [m/s^2] | max abs(DU - DU_hat) [rad/s^2] |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['name']} | {r['which'].replace('_', ' ')} | {r['t']:.2f} | {r['peak']['xi']:.2f} | "
                     f"{r['peak']['e_v']:.2f} | {r['peak']['e_p']:.2f} | {r['T']:.1f} | {r['u3_share']:.0%} | "
                     f"{r['tq_share']:.0%} | {', '.join(f'{x:.1f}' for x in r['dv_err'])} | "
                     f"{', '.join(f'{x:.0f}' for x in r['du_err'])} |")
    lines.append('')
    lines.append('Shares and estimation errors over the 0.5 s before the first exit t*; peaks over [0, 6] s.')
    print('\n'.join(lines))
    if a.md:
        with open(a.md, 'w') as f:
            f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
