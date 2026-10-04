#!/usr/bin/env python3
"""Section 9 validation of blf_control in SITL (before S1).

9.1 hover thrust = m g; thrust_norm vs MPC_THR_HOVER (and PX4's hover thrust estimator)
9.2 signs: position steps (BLF_STEP_AX 4..6) move the vehicle towards the new reference;
    torque/thrust steps (BLF_STEP_AX 0..3, identify_motor.py) have positive gain
9.3 observers: v_hat vs EKF velocity, Upsilon_hat vs Euler rates from the gyro (hover);
    Dv_hat, DU_hat vs the injected disturbance (hover with the S1 disturbances, BLF_SCEN = 2)
9.5 NaNs and saturation time

usage: validate.py --steps log_steps.ulg --dist log_hover_dist.ulg [--motor log_motor_steps.ulg] [--out dir]
"""
import argparse
import json
import os
import re

import numpy as np

from ulog_tools import load, vec


def hover_checks(b, P, d):
    st = b['state']
    ts = b['t_scen']
    h = np.where((st == 2) & (ts < 0))[0]
    h = h[h > h[0] + 2000][:5000]
    m, g = P['BLF_MASS'], 9.80665
    T, Ta, tn = b['thrust'][h], b['thrust_applied'][h], b['thrust_norm'][h]
    out = dict(T_hover=float(T.mean()), T_applied=float(Ta.mean()), mg=m * g, thrust_norm=float(tn.mean()),
               MPC_THR_HOVER=float(P.get('MPC_THR_HOVER', np.nan)))
    hte = d.get('hover_thrust_estimate')
    if hte is not None:
        v = (hte['valid'] > 0) & (hte['t'] > b['t'][h][0]) & (hte['t'] < b['t'][h][-1])
        if v.any():
            out['hover_thrust_estimate'] = float(hte['hover_thrust'][v].mean())
    out['rms_v_hat_minus_ekf'] = list(np.sqrt(np.mean((vec(b, 'v_hat')[h] - vec(b, 'v')[h]) ** 2, 0)))
    out['rms_ups_hat_minus_gyro'] = list(np.sqrt(np.mean((vec(b, 'upsilon_hat')[h] - vec(b, 'upsilon')[h]) ** 2, 0)))
    out['hover_rms_ep'] = float(np.sqrt(np.mean(np.sum(vec(b, 'e_p')[h] ** 2, 1))))
    return out


def step_checks(b, msgs):
    res = []
    for tm, msg in msgs:
        mm = re.search(r'step test: axis (\d+), amplitude ([-\d.]+), ([\d.]+) s', msg)
        if not mm:
            continue
        ax, A, T = int(mm.group(1)), float(mm.group(2)), float(mm.group(3))
        if ax < 4:
            continue
        k = ax - 4
        i0 = np.argmin(np.abs(b['t'] - tm))
        base = b['p_meas[%d]' % k][i0]
        pd = b['p_d[%d]' % k][i0 + int(0.5 * T * 1000)]
        p_mid = b['p_meas[%d]' % k][i0 + int(0.95 * T * 1000)]           # end of the +A half
        p_end = b['p_meas[%d]' % k][i0 + int(1.95 * T * 1000)]           # end of the -A half
        e = vec(b, 'e_p')[i0:i0 + int(2 * T * 1000)]
        res.append(dict(axis='xyz'[k], amplitude=A, T=T, dp_plus=float(p_mid - base), dp_minus=float(p_end - base),
                        sign_ok=bool(np.sign(p_mid - base) == np.sign(A) and np.sign(p_end - base) == -np.sign(A)),
                        tracked_fraction=float((p_mid - base) / A), max_abs_e=list(np.abs(e).max(0)),
                        pd_offset=float(pd - base)))
    return res


def dist_checks(b):
    ts = b['t_scen']
    i = np.where((ts >= 0) & (ts <= 6))[0]
    if len(i) < 100:
        return {}
    out = {}
    for name, tru, est in [('Dv', 'dv_true', 'dv_hat'), ('DU', 'du_true', 'du_hat')]:
        X, Y = vec(b, tru)[i], vec(b, est)[i]
        # the estimate also contains the model mismatch: compare after removing the mean offset of
        # the 1 s before the disturbance starts
        j = np.where((b['t'] >= b['t'][i[0]] - 1.0) & (b['t'] < b['t'][i[0]]))[0]
        off = vec(b, est)[j].mean(0)
        corr, rmse, gain = [], [], []
        for k in range(3):
            x, y = X[:, k], Y[:, k] - off[k]
            corr.append(float(np.corrcoef(x, y)[0, 1]) if np.std(x) > 1e-6 else float('nan'))
            rmse.append(float(np.sqrt(np.mean((y - x) ** 2))))
            gain.append(float(np.dot(x, y) / np.dot(x, x)) if np.dot(x, x) > 1e-9 else float('nan'))
        out[name] = dict(corr=corr, rmse=rmse, ls_gain=gain, amplitude=list(np.abs(X).max(0)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', required=True)
    ap.add_argument('--dist', required=True)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    d = load(a.steps, ['blf_debug', 'hover_thrust_estimate'])
    b, P = d['blf_debug'], d['_params']
    res = dict(hover=hover_checks(b, P, d), steps=step_checks(b, d['_messages']))
    dd = load(a.dist, ['blf_debug'])
    res['disturbance'] = dist_checks(dd['blf_debug'])
    for bb in (b, dd['blf_debug']):
        bad = [k for k, v in bb.items() if isinstance(v, np.ndarray) and v.dtype.kind == 'f' and not np.all(np.isfinite(v))]
        res.setdefault('nan_fields', []).extend(bad)
    print(json.dumps(res, indent=1, default=float))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(res, f, indent=1, default=float)


if __name__ == '__main__':
    main()
