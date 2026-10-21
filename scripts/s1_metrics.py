#!/usr/bin/env python3
"""Metrics of an S1 flight of blf_control (spec Sec. 6 cost and Sec. 10 metrics).

Window: scenario time t in [0, BLF_S1_T] from blf_debug (1 kHz). e_p = p - p_d with the EKF
position (the controller's measurement); e_v = EKF velocity - v_d; e_Theta = Theta - Theta_f.
RMS and max |e_p| over t > 1 s (as rep() of sdsim.py), bound ratios over the whole window.
Ground-truth |e_p| (Gazebo pose of base_link, EKF frame aligned at t = 0) reported alongside, and the
EKF position estimation error (EKF output - ground truth; raw, and with the constant offset at t = 0
removed for estimators whose origin differs from Gazebo's, i.e. GPS/baro).
DU_hat_3 (yaw-channel disturbance estimate) max and RMS over the window.

usage: s1_metrics.py log.ulg [--plot fig.png] [--json]
"""
import argparse
import json
import sys

import numpy as np

from ulog_tools import gt_base_position, load, vec

LP = np.array([0.097, 1.746, 1.746])
MV = np.array([0.485, 1.455, 1.164])
LT = np.array([1.4, 1.4, 2.1])
TAU_HOVER = np.array([2.427, 2.427, 0.223])   # x500 torque authority at hover [N m] (stock rotors)


def tau_hover(P):
    """Torque authority at hover [N m] of the logged airframe (rotor command u_h = m g / BLF_FMAX; the
    differential is limited by min(u_h, 1 - u_h)); x500 arm 0.174 m, moment constant 0.016 m."""
    F_max, m = P.get('BLF_FMAX'), P.get('BLF_MASS')
    if not F_max or not m:
        return TAU_HOVER
    u_h = m * 9.80665 / F_max
    d = min(u_h, 1.0 - u_h)
    return np.array([F_max * 0.174 * d, F_max * 0.174 * d, F_max * 0.016 * d])
SAT_U = (1 << 15) | (1 << 16) | (1 << 17) | (7 << 9) | (7 << 12)          # law saturations (u3, tilt, Tmax, D clips)
SAT_CLAMP = 0x1FF                                                         # barrier clamps (0.995 bound)
SAT_ACT = (1 << 18) | (7 << 19) | (1 << 22) | (1 << 23)                   # normalized setpoint clip / allocator


def s1_window(b, T1):
    ts = b['t_scen']
    i = np.where((ts >= 0) & (ts <= T1 + 1e-6))[0]
    return i


def metrics_from_debug(b, P, T1=None, gt=None, lpos=None, att_gt=None):
    """Metrics of one scenario segment of blf_debug (arrays of equal length)."""
    T1 = T1 or P.get('BLF_S1_T', 6.0)
    i = s1_window(b, T1)
    if len(i) < 100:
        return dict(ok=0, J=1e3, reason='no scenario samples')
    t = b['t_scen'][i]
    ep, ev, eT = vec(b, 'e_p')[i], vec(b, 'e_v')[i], vec(b, 'e_theta')[i]
    tau, T = vec(b, 'tau')[i], b['thrust'][i]
    sf = b['sat_flags'][i].astype(np.int64)
    j = t > 1.0
    n = np.linalg.norm(ep, axis=1)
    finite = bool(np.all(np.isfinite(np.c_[ep, ev, eT, tau, T])))
    lp = np.array([P.get('BLF_LP_X', LP[0]), P.get('BLF_LP_Y', LP[1]), P.get('BLF_LP_Z', LP[2])])
    mv = np.array([P.get('BLF_MV_X', MV[0]), P.get('BLF_MV_Y', MV[1]), P.get('BLF_MV_Z', MV[2])])
    lT = np.array([P.get('BLF_LT_R', LT[0]), P.get('BLF_LT_P', LT[1]), P.get('BLF_LT_Y', LT[2])])
    dur = max(t[-1] - t[0], 1e-3)
    m = dict(
        ok=int(finite and t[-1] > T1 - 0.01),
        comp=int(P.get('BLF_COMP', 1)), of=int(P.get('BLF_OF', 1)), scale=float(P.get('BLF_DIST_SCALE', 1.0)),
        rms_ep=float(np.sqrt(np.mean(n[j] ** 2))), max_ep=float(n[j].max()), max_ep_all=float(n.max()),
        mean_ep=[float(x) for x in ep[j].mean(0)], rms_ep_axes=[float(x) for x in np.sqrt(np.mean(ep[j] ** 2, 0))],
        r_ep=[float(x) for x in np.abs(ep).max(0) / lp], r_ev=[float(x) for x in np.abs(ev).max(0) / mv],
        r_eT=[float(x) for x in np.abs(eT).max(0) / lT],
        rms_eT=float(np.sqrt(np.mean(np.sum(eT[j] ** 2, 1)))),
        rms_eT_axes=[float(x) for x in np.sqrt(np.mean(eT[j] ** 2, 0))],
        max_T=float(T.max()), rms_T=float(np.sqrt(np.mean(T ** 2))), max_tau=[float(x) for x in np.abs(tau).max(0)],
        rms_tau=[float(x) for x in np.sqrt(np.mean(tau ** 2, 0))],
        tv_tau=[float(x) for x in np.sum(np.abs(np.diff(tau, axis=0)), 0) / dur],
        sat_u=float(np.mean((sf & SAT_U) != 0)), sat_clamp=float(np.mean((sf & SAT_CLAMP) != 0)),
        sat_act=float(np.mean((sf & SAT_ACT) != 0)), sat_any=float(np.mean(sf != 0)),
        nan=int(not finite),
    )
    # law with the barrier on xi (BLF_XI_BARRIER): bound ratio of xi_hat to b
    m['r_xi'] = []
    if int(P.get('BLF_XI_BARRIER', 0)) == 1 and 'xi_hat[0]' in b:
        bx = np.array([P.get('BLF_B_X', 1.0), P.get('BLF_B_Y', 1.0), P.get('BLF_B_Z', 1.0)])
        m['r_xi'] = [float(x) for x in np.abs(vec(b, 'xi_hat')[i]).max(0) / bx]
    m['r_max'] = float(max(m['r_ep'] + m['r_ev'] + m['r_eT'] + m['r_xi']))
    # yaw-channel disturbance estimate (Euler acceleration, rad/s^2) and the injected one
    du3, du3t = b['du_hat[2]'][i].astype(np.float64), b['du_true[2]'][i].astype(np.float64)
    m['du3_max'], m['du3_rms'] = float(np.abs(du3).max()), float(np.sqrt(np.mean(du3 ** 2)))
    m['du3_true_max'] = float(np.abs(du3t).max())
    m['du3_err_rms'] = float(np.sqrt(np.mean((du3 - du3t) ** 2)))
    # ground truth (Gazebo pose of base_link, ~60 Hz), aligned with the EKF at the scenario start
    if gt is not None and lpos is not None and len(gt['t']) > 10:
        tw = b['t'][i]
        pgb = gt_base_position(gt, att_gt)
        tl = lpos['timestamp_sample'] * 1e-6 if 'timestamp_sample' in lpos else lpos['t']
        k0 = np.argmin(np.abs(gt['t'] - tw[0]))
        pe0 = np.array([np.interp(gt['t'][k0], tl, lpos[a]) for a in 'xyz'])
        off = pe0 - pgb[k0]
        sel = (gt['t'] >= tw[0]) & (gt['t'] <= tw[-1])
        # EKF position estimation error at the ground-truth samples
        pe = np.column_stack([np.interp(gt['t'][sel], tl, lpos[a]) for a in 'xyz'])
        est = pe - pgb[sel]
        ne, na = np.linalg.norm(est, axis=1), np.linalg.norm(est - off, axis=1)
        if len(ne):
            m['est_rms'], m['est_max'] = float(np.sqrt(np.mean(ne ** 2))), float(ne.max())
            m['est_rms_axes'] = [float(x) for x in np.sqrt(np.mean(est ** 2, 0))]
            m['est_rms_aligned'], m['est_max_aligned'] = float(np.sqrt(np.mean(na ** 2))), float(na.max())
        pg = pgb[sel] + off
        pd = np.c_[[np.interp(gt['t'][sel], tw, b[f'p_d[{a}]'][i]) for a in range(3)]].T
        eg = pg - pd
        tg = gt['t'][sel] - tw[0]
        ng = np.linalg.norm(eg, axis=1)
        jg = tg > 1.0
        if jg.any():
            m['gt_rms_ep'] = float(np.sqrt(np.mean(ng[jg] ** 2)))
            m['gt_max_ep'] = float(ng[jg].max())
            m['gt_r_ep'] = [float(x) for x in np.abs(eg).max(0) / lp]
    # spec cost (Sec. 6)
    ratios = np.array(m['r_ep'] + m['r_ev'] + m['r_eT'] + m['r_xi'])
    m['J'] = float(m['rms_ep'] + m['max_ep'] + 5.0 * np.sum(np.maximum(0, ratios - 0.92))
                   + 0.2 * m['rms_eT'] + 0.01 * float(np.sum(np.array(m['tv_tau']) / tau_hover(P)))
                   + 0.2 * m['sat_act'])
    return m


TOPICS = ['blf_debug', 'vehicle_local_position_groundtruth', 'vehicle_local_position', 'vehicle_attitude_groundtruth']


def metrics(path, T1=None):
    d = load(path, TOPICS)
    m = metrics_from_debug(d['blf_debug'], d['_params'], T1, d.get('vehicle_local_position_groundtruth'),
                           d.get('vehicle_local_position'), d.get('vehicle_attitude_groundtruth'))
    m['log'] = path
    return m


def summary(m):
    if not m.get('ok'):
        return f"FAILED ({m.get('reason', 'incomplete/NaN')})"
    return (f"RMS {m['rms_ep']*1e3:.1f} mm max {m['max_ep']*1e3:.1f} mm | r_ep {np.round(m['r_ep'], 2)} "
            f"r_ev {np.round(m['r_ev'], 2)} r_eT {np.round(m['r_eT'], 2)} | eT {m['rms_eT']:.3f} rad | "
            f"TV {np.round(m['tv_tau'], 1)} | sat act {m['sat_act']*100:.0f}% law {m['sat_u']*100:.0f}%")


def plot(path, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d = load(path, ['blf_debug'])
    b = d['blf_debug']
    ts = b['t_scen']
    i = np.where(ts >= -1)[0]
    t = b['t'][i] - b['t'][i][np.argmax(ts[i] >= 0)]
    fig, ax = plt.subplots(5, 3, figsize=(15, 13), sharex=True)
    for k in range(3):
        ax[0, k].plot(t, b[f'e_p[{k}]'][i]); ax[0, k].axhline(LP[k], ls='-.'); ax[0, k].axhline(-LP[k], ls='-.')
        ax[0, k].set_ylabel(f'e_p{k+1}')
        ax[1, k].plot(t, b[f'e_v[{k}]'][i]); ax[1, k].axhline(MV[k], ls='-.'); ax[1, k].axhline(-MV[k], ls='-.')
        ax[1, k].set_ylabel(f'e_v{k+1}')
        ax[2, k].plot(t, b[f'theta[{k}]'][i], label='theta'); ax[2, k].plot(t, b[f'theta_f[{k}]'][i], label='theta_f')
        ax[2, k].set_ylabel(f'theta{k+1}'); ax[2, k].legend(fontsize=7)
        ax[3, k].plot(t, b[f'tau[{k}]'][i], label='tau'); ax[3, k].plot(t, b[f'tau_applied[{k}]'][i], label='applied')
        ax[3, k].set_ylabel(f'tau{k+1}'); ax[3, k].legend(fontsize=7)
        ax[4, k].plot(t, b[f'dv_true[{k}]'][i], label='Dv'); ax[4, k].plot(t, b[f'dv_hat[{k}]'][i], label='Dv_hat')
        ax[4, k].set_ylabel(f'Dv{k+1}'); ax[4, k].legend(fontsize=7)
    ax[0, 2].plot(t, -b['p[2]'][i] * 0 + 0, lw=0)
    for a in ax.ravel():
        a.grid(True, ls=':')
    fig.tight_layout()
    fig.savefig(out, dpi=60)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('--plot', default='')
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args()
    for f in a.logs:
        m = metrics(f)
        if a.json:
            print(json.dumps(m))
        else:
            if not m.get('ok') and 'reason' in m:
                print(f, m['reason'])
                continue
            print(f"{f}: ok={m['ok']} comp={m['comp']} of={m['of']} scale={m['scale']:.2f}  J={m['J']:.3f}")
            print(f"  |e_p| (t>1): RMS {m['rms_ep']*1e3:.1f} mm, max {m['max_ep']*1e3:.1f} mm"
                  + (f"   ground truth: RMS {m['gt_rms_ep']*1e3:.1f} mm, max {m['gt_max_ep']*1e3:.1f} mm" if 'gt_rms_ep' in m else ''))
            print(f"  ratios e_p {np.round(m['r_ep'], 3)}  e_v {np.round(m['r_ev'], 3)}  e_Theta {np.round(m['r_eT'], 3)}  (max {m['r_max']:.3f})")
            print(f"  RMS e_Theta {m['rms_eT']:.4f} rad {np.round(m['rms_eT_axes'], 4)}; T max {m['max_T']:.2f} N RMS {m['rms_T']:.2f} N; "
                  f"|tau| max {np.round(m['max_tau'], 3)} RMS {np.round(m['rms_tau'], 3)} N m; TV {np.round(m['tv_tau'], 2)} N m/s")
            print(f"  saturation time: law {m['sat_u']*100:.1f} %, barrier clamps {m['sat_clamp']*100:.1f} %, "
                  f"actuator/allocator {m['sat_act']*100:.1f} %, any {m['sat_any']*100:.1f} %")
            print(f"  |DU_hat_3| max {m['du3_max']:.3f} RMS {m['du3_rms']:.3f} rad/s^2 (injected max {m['du3_true_max']:.3f}, "
                  f"RMS estimation error {m['du3_err_rms']:.3f})")
            if 'est_rms' in m:
                print(f"  EKF position error vs ground truth: RMS {m['est_rms']*1e3:.1f} mm, max {m['est_max']*1e3:.1f} mm "
                      f"(axes {np.round(np.array(m['est_rms_axes'])*1e3, 1)} mm); offset at t=0 removed: "
                      f"RMS {m['est_rms_aligned']*1e3:.1f} mm, max {m['est_max_aligned']*1e3:.1f} mm")
        if a.plot:
            plot(f, a.plot)
