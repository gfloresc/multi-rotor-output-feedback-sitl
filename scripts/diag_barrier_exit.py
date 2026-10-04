#!/usr/bin/env python3
"""Failure mode of the BLF (x axis) in the S3 helix with wind: time sequence of the runs that lost control.

For every BLF helix run of results/<tag>_runs.json with bound ratio > 5 (loss of control), from blf_debug (1 kHz):
  - onset of saturation: first law saturation (tilt / T_max / u_3) and first actuator saturation (normalized
    torque/thrust clip, allocator), and start of the saturated episode that precedes the barrier exit;
  - |e_v1_hat| >= 0.995 mv1 (velocity barrier term clamped), last up-crossing of |eps_1| through lp1/sqrt(3) (where
    d alpha_1/d eps_1 = -k1 (lp1^2 - 3 eps_1^2) and alpha_dot_1 change sign) and first |e_p1| >= 0.995 lp1 (position
    barrier term clamped: exit of the barrier);
  - attitude before the exit (errors Theta - Theta_f, torque saturation);
  - alpha_1, alpha_dot_1 (recomputed with the logged gains, as BlfCore) and the terms of u_1 before the saturations:
    -b(eps_1), -c(e_v1), -sigma_1 xi_1, alpha_dot_1, -Dv_hat_1, 0.5 alpha_1; share of alpha_dot_1 in u_1 and share of the
    time with alpha_dot_1 e_v1 > 0 (positive velocity feedback);
  - after the exit: successive peaks of |e_p1| (growth) and the state at the switchings of u_1 (braking starts only
    once e_p1 is back inside the set, where the clamped velocity term exceeds the position term).
Figure (results/paper_figures/S3/failure_sequence.{pdf,png}): sequence of one failed run.

usage: diag_barrier_exit.py [--tag S3] [--run 'BLF paper,6 m/s,1']
"""
import argparse
import json
import os

import numpy as np

import paper_figures as pf  # noqa: F401  (plots.py style)
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from run_S3 import segments
from ulog_tools import load

OUT = os.path.join(ROOT, 'results', 'paper_figures', 'S3')
LOST = 5.0
SAT_LAW = (1 << 15) | (1 << 16) | (1 << 17)
SAT_ACT = (1 << 18) | (7 << 19) | (1 << 22) | (1 << 23)
SAT_TQ = (7 << 19)


def scenario(log, seg):
    d = load(log, ['blf_debug'])
    b, P = d['blf_debug'], d['_params']
    i0, i1 = segments(b)[seg]
    return {k: v[i0:i1] for k, v in b.items() if isinstance(v, np.ndarray) and len(v) == len(b['t_scen'])}, P


def gains(P, i=0):
    ax = 'XYZ'[i]
    return dict(k=P[f'BLF_K_{ax}'], s=P[f'BLF_SIG_{ax}'], l=P[f'BLF_LP_{ax}'], m=P[f'BLF_MV_{ax}'], c=0.995)


def barrier_ext(x, l, rho):
    """BlfCore barrierExt: x / (l^2 - x^2) for |x| <= rho l, C1 linear continuation beyond."""
    a = rho * l
    d = l * l - a * a
    inside = x / np.where(np.abs(x) <= a, l * l - x * x, 1.0)
    outside = np.sign(x) * (a / d + (l * l + a * a) / (d * d) * (np.abs(x) - a))
    return np.where(np.abs(x) <= a, inside, outside)


def virtual_control_ext(x, l, k, xa):
    """BlfCore virtualControlExt: alpha and d alpha/dx, C1 linear continuation beyond xa."""
    xs = np.sign(x) * xa
    da_out = -k * (l * l - 3 * xa * xa)
    alpha = np.where(np.abs(x) <= xa, -k * (l * l - x * x) * x, -k * (l * l - xa * xa) * xs + da_out * (x - xs))
    da = np.where(np.abs(x) <= xa, -k * (l * l - 3 * x * x), da_out)
    return alpha, da


def terms(S, P, i=0):
    """Terms of u_i of BlfCore::control recomputed from the log: paper law (errors clamped to 0.995 of the bounds) or,
    with BLF_SAFE_EXT = 1, the safe extension (BLF_SAFE_RHO)."""
    G = gains(P, i)
    l, m, k, s = G['l'], G['m'], G['k'], G['s']
    ep, ev = S[f'e_p[{i}]'].astype(float), S[f'e_v_hat[{i}]'].astype(float)
    if int(P.get('BLF_SAFE_EXT', 0)) == 1:
        rho = float(P.get('BLF_SAFE_RHO', 0.9))
        eps = ep
        alpha, da = virtual_control_ext(ep, l, k, min(rho, 1 / np.sqrt(3)) * l)
        adot = da * ev
        bp, bv = barrier_ext(ep, l, rho), barrier_ext(ev, m, rho)
    else:
        eps = np.clip(ep, -G['c'] * l, G['c'] * l)
        evc = np.clip(ev, -G['c'] * m, G['c'] * m)
        alpha = -k * (l * l - eps * eps) * eps
        adot = -k * (l * l - 3 * eps * eps) * ev
        bp, bv = eps / (l * l - eps * eps), evc / (m * m - evc * evc)
    xi = ev - alpha
    T = dict(bp=-bp, bv=-bv, sig=-s * xi, adot=adot, dv=-S[f'dv_hat[{i}]'].astype(float), half=0.5 * alpha)
    T['raw'] = sum(T.values()) + S[f'a_d[{i}]'] + (-9.80665 if i == 2 else 0.0)
    return eps, alpha, adot, T


def first(t, mask, after=-np.inf):
    idx = np.where(mask & (t >= after))[0]
    return float(t[idx[0]]) if len(idx) else np.nan


def episode_start(t, mask, t_end, gap=0.03):
    """Start of the contiguous (gaps < gap merged) interval of mask that contains or precedes t_end."""
    idx = np.where(mask & (t <= t_end))[0]
    if not len(idx):
        return np.nan
    j = len(idx) - 1
    while j > 0 and t[idx[j]] - t[idx[j - 1]] < gap:
        j -= 1
    return float(t[idx[j]])


def sequence(S, P):
    t = S['t_scen'].astype(float)
    G = gains(P)
    l, m = G['l'], G['m']
    eps, alpha, adot, T = terms(S, P)
    ep, ev, u = S['e_p[0]'], S['e_v_hat[0]'], S['u[0]']
    sf = S['sat_flags'].astype(np.int64)
    w = t >= 0
    ev_out = (np.abs(ev) >= G['c'] * m) & w
    t_exit = first(t, (np.abs(ep) >= G['c'] * l) & w)
    r3 = np.abs(eps) > l / np.sqrt(3)
    up = np.where(r3[1:] & ~r3[:-1] & (t[1:] >= 0) & (t[1:] <= t_exit))[0] + 1
    t_r3 = float(t[up[-1]]) if len(up) else (0.0 if r3[w][0] else np.nan)
    sat = ((sf & (SAT_LAW | SAT_ACT)) != 0) & w
    E = dict(t_sat_law=first(t, ((sf & SAT_LAW) != 0) & w), t_sat_act=first(t, ((sf & SAT_ACT) != 0) & w),
             t_sat_episode=episode_start(t, sat, t_exit),
             t_sat_law_sust=episode_start(t, ((sf & SAT_LAW) != 0) & w, t_exit), t_ev_first=first(t, ev_out),
             t_ev_last=episode_start(t, ev_out, t_exit, gap=0.005), t_r3_first=first(t, r3 & w), t_r3_last=t_r3,
             t_exit=t_exit)
    # attitude before the exit: errors Theta - Theta_f and actual tilt
    pre = (t >= t_exit - 0.5) & (t <= t_exit)
    eT = np.degrees(np.column_stack([S[f'theta[{k}]'] - S[f'theta_f[{k}]'] for k in range(3)]))
    E['att_err_max_pre_deg'] = [float(np.abs(eT[pre, k]).max()) for k in range(3)] if pre.any() else [np.nan] * 3
    E['tq_sat_frac_pre'] = float(np.mean((sf[pre] & SAT_TQ) != 0)) if pre.any() else np.nan
    big = (np.abs(eT[:, 0]) > 20) | (np.abs(eT[:, 2]) > 20)
    E['t_att_loss'] = first(t, big & (t >= t_exit - 1.0) & (t <= t_exit))
    # alpha_1, alpha_dot_1 against u_1 from the last lp/sqrt(3) crossing to 2 s after the exit
    t_end_w = t_exit + 2.0 if np.isfinite(t_exit) else 6.0
    win = (t >= (t_r3 if np.isfinite(t_r3) else 0.0)) & (t <= t_end_w)
    if not win.any():
        win = w & (t <= 6.0)
    E['alpha_max'] = float(np.abs(alpha[win]).max())
    E['adot_max'] = float(np.abs(adot[win]).max())
    E['u_abs_med'] = float(np.median(np.abs(u[win])))
    E['raw_abs_med'] = float(np.median(np.abs(T['raw'][win])))
    E['adot_share_med'] = float(np.median(np.abs(adot[win]) / np.maximum(np.abs(T['raw'][win]), 1e-9)))
    E['adot_share_max'] = float(np.max(np.abs(adot[win]) / np.maximum(np.abs(T['raw'][win]), 1e-9)))
    E['posfb_frac'] = float(np.mean(adot[win] * ev[win] > 0))
    E['k_lp2'] = float(G['k'] * l * l)
    # after the exit: peaks of |e_p1| between zero crossings, and braking (u_1 opposing e_v1) onset
    post = (t >= t_exit) if np.isfinite(t_exit) else np.zeros(len(t), bool)
    tp, epp = t[post], ep[post]
    zc = np.where(np.sign(epp[1:]) != np.sign(epp[:-1]))[0]
    bounds_ = np.r_[0, zc + 1, len(epp)]
    E['peaks_m'] = [float(np.abs(epp[a:b_]).max()) for a, b_ in zip(bounds_[:-1], bounds_[1:]) if b_ - a > 20][:6]
    # switchings of u_1 after the exit: state where braking starts (u_1 e_v1 < 0 after u_1 e_v1 > 0)
    up_, evp = u[post], ev[post]
    acc = up_ * evp
    sw = np.where((acc[1:] < 0) & (acc[:-1] >= 0) & (np.abs(evp[1:]) > 1.0))[0] + 1
    E['brake_start'] = [dict(t=float(tp[j]), e_p1=float(epp[j]), e_v1=float(evp[j]), r=float(epp[j] / l)) for j in sw[:6]]
    E['t_end'] = float(np.nanmax(t))
    return E, dict(t=t, ep=ep, ev=ev, u=u, eps=eps, alpha=alpha, adot=adot, T=T, eT=eT, sf=sf, S=S)


def figure(D, P, E, title, out):
    t, S = D['t'], D['S']
    G = gains(P)
    l, m = G['l'], G['m']
    t1 = min(E['t_exit'] + 3.0, float(np.nanmax(t)))
    w = (t >= 0.0) & (t <= t1)
    tt = t[w]
    fig, ax = plt.subplots(6, 1, figsize=(7.2, 10.0), sharex=True, layout='constrained',
                           gridspec_kw=dict(height_ratios=[1.2, 1.0, 1.4, 0.8, 1.1, 0.8]))
    ev_c = ('t_sat_law_sust', 't_ev_last', 't_r3_last', 't_exit')
    lab_c = {'t_sat_law_sust': r'sustained saturation of $u$',
             't_ev_last': r'$|\hat e_{v1}|=0.995\,m_{v1}$',
             't_r3_last': r'$|\epsilon_1|=l_{p1}/\sqrt{3}$', 't_exit': r'$|e_{p1}|=0.995\,l_{p1}$'}
    col_c = {'t_sat_law_sust': '0.5', 't_ev_last': 'tab:orange', 't_r3_last': 'tab:purple', 't_exit': 'tab:red'}
    for a in ax:
        for k in ev_c:
            if np.isfinite(E[k]):
                a.axvline(E[k], color=col_c[k], lw=0.9, ls='-', zorder=0)
    leg = dict(fontsize=7, loc='lower left', bbox_to_anchor=(0.0, 1.0, 1.0, 0.0), mode='expand', borderaxespad=0.15)
    # (a) e_p1 / lp1
    a = ax[0]
    a.plot(tt, D['ep'][w] / l, 'k', lw=1.0)
    for v, ls, lab in ((1 / np.sqrt(3), ':', r'$\pm l_{p1}/\sqrt{3}$'), (0.9, '--', r'$\pm 0.9\,l_{p1}$'), (0.995, '-', r'$\pm 0.995\,l_{p1}$')):
        for sgn in (1, -1):
            a.axhline(sgn * v, color='b', lw=0.7, ls=ls, label=lab if sgn > 0 else None)
    a.set_yscale('symlog', linthresh=1.0, linscale=1.5)
    a.set_ylabel(r'$e_{p1}/l_{p1}$')
    a.legend(ncol=3, **leg)
    # (b) e_v1 / mv1
    a = ax[1]
    a.plot(tt, D['ev'][w] / m, 'k', lw=1.0)
    for sgn in (1, -1):
        a.axhline(sgn * 0.995, color='b', lw=0.7)
        a.axhline(sgn * 0.9, color='b', lw=0.7, ls='--')
    a.set_yscale('symlog', linthresh=1.0, linscale=1.5)
    a.set_ylabel(r'$\hat e_{v1}/m_{v1}$')
    # (c) terms of u_1 (before the saturations), symlog
    a = ax[2]
    T = D['T']
    a.plot(tt, T['bp'][w], color='tab:red', lw=0.9, label=r'$-\epsilon_1/(l_{p1}^2-\epsilon_1^2)$')
    a.plot(tt, T['bv'][w], color='tab:orange', lw=0.9, label=r'$-\hat e_{v1}/(m_{v1}^2-\hat e_{v1}^2)$')
    a.plot(tt, T['sig'][w], color='tab:green', lw=0.8, label=r'$-\sigma_1\hat\xi_1$')
    a.plot(tt, T['adot'][w], color='tab:purple', lw=1.2, label=r'$\dot\alpha_1$')
    a.plot(tt, D['u'][w], 'k', lw=1.0, label=r'$u_1$ aplicado')
    a.set_yscale('symlog', linthresh=0.1, linscale=0.8)
    a.set_ylabel(r'$u_1$ and its terms [m/s$^2$]')
    a.legend(ncol=5, **leg)
    # (d) alpha_1, alpha_dot_1 (linear)
    a = ax[3]
    a.plot(tt, D['alpha'][w] * 1e6, color='tab:blue', lw=1.0, label=r'$\alpha_1$ [$\mu$m/s]')
    a.plot(tt, D['adot'][w] * 1e3, color='tab:purple', lw=1.0, label=r'$\dot\alpha_1$ [mm/s$^2$]')
    a.axhline(0, color='0.6', lw=0.5)
    a.set_ylabel(r'$\alpha_1$, $\dot\alpha_1$')
    a.legend(ncol=2, **leg)
    # (e) attitude
    a = ax[4]
    for k, (c, n) in enumerate((('tab:blue', r'\phi'), ('k', r'\theta'), ('tab:green', r'\psi'))):
        a.plot(tt, np.degrees(S[f'theta[{k}]'][w]), color=c, lw=1.0, label=f'${n}$')
        a.plot(tt, np.degrees(S[f'theta_f[{k}]'][w]), color=c, lw=0.8, ls='--', label=f'${n}_f$')
    a.set_ylabel('actitud [grados]')
    a.legend(ncol=6, **leg)
    # (f) saturation raster
    a = ax[5]
    sf = D['sf'][w]
    rows_ = [(r'tilt/$T_{max}$/$u_3$', SAT_LAW), ('par normalizado', SAT_TQ), ('asignador', (1 << 22) | (1 << 23)),
             (r'$|\hat e_{v1}|\geq 0.995\,m_{v1}$', 1 << 3), (r'$|e_{p1}|\geq 0.995\,l_{p1}$', 1 << 0)]
    for r, (n, mask) in enumerate(rows_):
        on = (sf & mask) != 0
        a.fill_between(tt, r - 0.4, r + 0.4, where=on, color='0.3', step='mid', lw=0)
    a.set_yticks(range(len(rows_)))
    a.set_yticklabels([n for n, _ in rows_], fontsize=7)
    a.set_ylim(-0.6, len(rows_) - 0.4)
    a.set_xlabel(r'$t$ [s]')
    a.set_xlim(tt[0], tt[-1])
    handles = [plt.Line2D([], [], color=col_c[k], lw=0.9) for k in ev_c]
    fig.legend(handles, [lab_c[k] for k in ev_c], loc='outside lower center', ncol=4, fontsize=7.5)
    fig.suptitle(title, fontsize=9)
    fig.align_ylabels(ax)
    for ext in ('pdf', 'png'):
        fig.savefig(f'{out}.{ext}', dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='S3')
    ap.add_argument('--run', default='BLF paper,6 m/s,1', help='controller,wind,rep of the run of the figure')
    ap.add_argument('--out', default=os.path.join(OUT, 'failure_sequence'))
    ap.add_argument('--log', default='', help='figure of this log (segment --seg, title --title) instead of the table')
    ap.add_argument('--seg', type=int, default=0)
    ap.add_argument('--title', default='')
    a = ap.parse_args()
    if a.log:
        S, P = scenario(a.log if os.path.isabs(a.log) else os.path.join(ROOT, a.log), a.seg)
        E, D = sequence(S, P)
        figure(D, P, E, a.title, a.out)
        print('figure', a.out, {k: E[k] for k in ('t_sat_law_sust', 't_ev_last', 't_r3_last', 't_exit')}, 'peaks', np.round(E['peaks_m'], 2))
        return
    R = json.load(open(os.path.join(ROOT, 'results', f'{a.tag}_runs.json')))['rows']
    lost = [m for m in R if m['case'] == 'helix' and m['controller'].startswith('BLF') and m.get('r_max', 0) > LOST]
    res = []
    for m in sorted(lost, key=lambda x: (x['controller'], x['wind'], x['rep'])):
        S, P = scenario(os.path.join(ROOT, m['log']), m['seg'])
        E, D = sequence(S, P)
        E.update(controller=m['controller'], wind=m['wind'], rep=m['rep'], log=m['log'], seg=m['seg'])
        res.append(E)
        print(f"{m['controller']:10s} {m['wind']:14s} r{m['rep']}: sat law {E['t_sat_law']:.3f} act {E['t_sat_act']:.3f} "
              f"episode {E['t_sat_episode']:.3f} | ev>=.995 first {E['t_ev_first']:.3f} last {E['t_ev_last']:.3f} | "
              f"eps>l/sqrt3 first {E['t_r3_first']:.3f} last {E['t_r3_last']:.3f} | exit {E['t_exit']:.3f} | "
              f"att err pre (deg) {np.round(E['att_err_max_pre_deg'], 0)} tq sat {E['tq_sat_frac_pre']:.2f} t_att {E['t_att_loss']:.3f}")
        print(f"    |alpha1| <= {E['alpha_max']:.2e} m/s, |alpha_dot1| <= {E['adot_max']:.3f} m/s^2, median |u1| {E['u_abs_med']:.1f}, "
              f"median |u1 raw| {E['raw_abs_med']:.0f}; alpha_dot share median {E['adot_share_med']:.1e} max {E['adot_share_max']:.1e}; "
              f"alpha_dot*e_v>0 {E['posfb_frac']*100:.0f}% | peaks |e_p1| {np.round(E['peaks_m'], 2)} | brake starts "
              + ', '.join(f"(t {x['t']:.2f}: e_p1/l {x['r']:+.2f}, e_v1 {x['e_v1']:+.1f})" for x in E['brake_start'][:4]))
        ctrl, wind, rep = a.run.split(',')
        if m['controller'] == ctrl and m['wind'] == wind and m['rep'] == int(rep):
            os.makedirs(os.path.dirname(a.out), exist_ok=True)
            lab = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': r'BLF, COMP$=0$'}[ctrl]
            wl = wind
            figure(D, P, E, rf'{lab}, helix, wind {wl}, run {int(rep) + 1}, law of the paper '
                   r'(no extension)', a.out)
            print('figure', a.out)
    json.dump(res, open(os.path.join(ROOT, 'results', f'{a.tag}_failure_sequence.json'), 'w'), indent=1, default=float)
    lines = ['| controller | wind | rep | sustained sat. of u [s] | \\|e_v1\\| = 0.995 mv1 [s] | \\|eps_1\\| = lp1/sqrt3 [s] | '
             '\\|e_p1\\| = 0.995 lp1 [s] | max att. error before exit (roll, pitch, yaw) [deg] | max \\|alpha_1\\| [m/s] | '
             'max \\|alpha_dot_1\\| [m/s^2] | median \\|alpha_dot_1\\| / \\|u_1 raw\\| | alpha_dot_1 e_v1 > 0 [% of time] | '
             'peaks of \\|e_p1\\| after exit [m] | braking onset (e_p1/lp1, e_v1 [m/s]) |', '|' + '---|' * 14]
    for E in res:
        br = ', '.join(f"({x['r']:+.2f}, {x['e_v1']:+.1f})" for x in E['brake_start'][:3])
        lines.append(f"| {E['controller']} | {E['wind']} | {E['rep'] + 1} | {E['t_sat_law_sust']:.3f} | {E['t_ev_last']:.3f} | "
                     f"{E['t_r3_last']:.3f} | {E['t_exit']:.3f} | {', '.join(f'{v:.0f}' for v in E['att_err_max_pre_deg'])} | "
                     f"{E['alpha_max']:.1e} | {E['adot_max']:.2f} | {E['adot_share_med']:.0e} | {E['posfb_frac'] * 100:.0f} | "
                     f"{', '.join(f'{v:.2f}' for v in E['peaks_m'][:5])} | {br} |")
    open(os.path.join(ROOT, 'results', f'{a.tag}_failure_sequence.md'), 'w').write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
