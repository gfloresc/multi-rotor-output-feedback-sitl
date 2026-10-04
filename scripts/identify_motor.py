#!/usr/bin/env python3
"""Identify the effective actuator dynamics of the SITL loop (Sec. 5: BLF_TAU_MOT).

Model:  J domega/dt = lag(tau_alloc(t - d)),  lag = first-order with time constant tau_m
(optionally asymmetric up/down is not separable at the torque level; a single tau_m is fitted).
tau_alloc: torque of the rotor commands of the control allocator (actuator_motors x CA_ROTOR
geometry), measured angular acceleration from the raw gyro (sensor_combined, 1 kHz); both
signals are filtered with the same zero-phase low-pass before the least-squares fit.
Also fits the thrust channel: m (specific force) vs lag(T_alloc(t - d)).

usage: identify_motor.py log.ulg [t0 t1] [--axis 0|1|2|3]
"""
import argparse
import numpy as np
from scipy.signal import butter, filtfilt, lfilter
from ulog_tools import load, vec

ap = argparse.ArgumentParser()
ap.add_argument('log')
ap.add_argument('--t0', type=float, default=None)
ap.add_argument('--t1', type=float, default=None)
ap.add_argument('--axes', default='0,1,2,3')
ap.add_argument('--cut', type=float, default=60.0, help='zero-phase low-pass cutoff [Hz]')
ap.add_argument('--steps', action='store_true', help='fit each step test of the log (STATUSTEXT windows)')
ap.add_argument('--plot', default='', help='figure of the step responses (with --steps)')
a = ap.parse_args()

d = load(a.log, ['actuator_motors', 'sensor_combined', 'blf_debug'])
P = d['_params']
m = P['BLF_MASS']
J = np.array([P['BLF_JXX'], P['BLF_JYY'], P['BLF_JZZ']])
n = int(P['CA_ROTOR_COUNT'])
B = np.zeros((4, n))   # rows: Mx My Mz T
for i in range(n):
    r = np.array([P[f'CA_ROTOR{i}_PX'], P[f'CA_ROTOR{i}_PY'], P.get(f'CA_ROTOR{i}_PZ', 0.0)])
    ax_ = np.array([P.get(f'CA_ROTOR{i}_AX', 0.0), P.get(f'CA_ROTOR{i}_AY', 0.0), P.get(f'CA_ROTOR{i}_AZ', -1.0)])
    ax_ /= np.linalg.norm(ax_)
    ct, km = P[f'CA_ROTOR{i}_CT'], P[f'CA_ROTOR{i}_KM']
    B[:3, i] = ct * np.cross(r, ax_) - ct * km * ax_
    B[3, i] = -ct * ax_[2]
am = d['actuator_motors']
U = np.nan_to_num(np.column_stack([am[f'control[{i}]'] for i in range(n)]))
W = U @ B.T                              # (N, 4): Mx My Mz T
sc = d['sensor_combined']
gyr = vec(sc, 'gyro_rad')
acc = vec(sc, 'accelerometer_m_s2')
# common 1 kHz time base
t0 = max(am['t'][0], sc['t'][0]) if a.t0 is None else a.t0
t1 = min(am['t'][-1], sc['t'][-1]) if a.t1 is None else a.t1
if a.t0 is None:
    bd = d['blf_debug']
    h = bd['t'][bd['state'] == 2]
    t0, t1 = h[0] + 1.0, h[-1]
tt = np.arange(t0, t1, 0.001)
Wi = np.column_stack([np.interp(tt, am['t'], W[:, k]) for k in range(4)])
gi = np.column_stack([np.interp(tt, sc['t'], gyr[:, k]) for k in range(3)])
ai = np.interp(tt, sc['t'], acc[:, 2])
bb, aa = butter(2, a.cut / 500.0)
alpha = np.gradient(filtfilt(bb, aa, gi, axis=0), 0.001, axis=0)
spec_f = filtfilt(bb, aa, ai)


def lag(x, tau, dly):
    k = int(round(dly / 0.001))
    y = np.concatenate([np.full(k, x[0]), x[:len(x) - k]]) if k > 0 else x.copy()
    if tau <= 0:
        return y
    c = np.exp(-0.001 / tau)
    return lfilter([1 - c], [1, -c], y, zi=[y[0] * c])[0]


names = ['roll', 'pitch', 'yaw', 'thrust']


def signals(ax_i):
    if ax_i < 3:
        return J[ax_i] * alpha[:, ax_i], Wi[:, ax_i]
    return -m * spec_f, Wi[:, 3]      # thrust from the specific force along -z body


def fit(y, u, sel, fixed_delay=None):
    best = None
    delays = [fixed_delay] if fixed_delay is not None else np.arange(0.0, 0.0205, 0.001)
    for dly in delays:
        for tau in np.arange(0.0, 0.0605, 0.0005):
            yh = filtfilt(bb, aa, lag(u, tau, dly))
            A = np.column_stack([yh, np.ones_like(yh)])[sel]       # gain + offset (bias, disturbance)
            coef, *_ = np.linalg.lstsq(A, y[sel], rcond=None)
            e = y[sel] - A @ coef
            r2 = 1 - np.var(e) / np.var(y[sel])
            if best is None or r2 > best[0]:
                best = (r2, dly, tau, coef[0], coef[1])
    return best


if not a.steps:
    for ax_i in [int(x) for x in a.axes.split(',')]:
        y, u = signals(ax_i)
        sel = slice(50, -50)
        r2, dly, tau, gain, _ = fit(y, u, sel)
        print(f'{names[ax_i]:6s}: delay {dly*1e3:4.1f} ms, tau_m {tau*1e3:5.1f} ms, gain {gain:.3f}, R2 {r2:.4f}  '
              f'(signal RMS {np.std(u):.3f})')
else:
    import re
    steps = []
    for tm, msg in d['_messages']:
        mm = re.search(r'step test: axis (\d+), amplitude ([-\d.]+), ([\d.]+) s', msg)
        if mm:
            steps.append((tm, int(mm.group(1)), float(mm.group(2)), float(mm.group(3))))
    figs = []
    for tm, ax_i, amp, T in steps:
        if ax_i > 3:
            continue
        y, u = signals(ax_i)
        w = (tt > tm - 0.05) & (tt < tm + 2 * T + 0.3)
        r2, dly, tau, gain, off = fit(y, u, w)
        line = f'{names[ax_i]:6s} step {amp:+.3f} ({T:.3f} s): delay {dly*1e3:4.1f} ms, tau_m {tau*1e3:5.1f} ms, gain {gain:.3f}, R2 {r2:.4f}'
        if ax_i == 3:   # rising (+A) and falling (-A) halves separately, delay fixed
            up = (tt > tm - 0.02) & (tt < tm + T)
            dn = (tt > tm + T - 0.02) & (tt < tm + 2 * T)
            r_up = fit(y, u, up, fixed_delay=dly)
            r_dn = fit(y, u, dn, fixed_delay=dly)
            line += f'  | +A half tau {r_up[2]*1e3:.1f} ms (R2 {r_up[0]:.3f}), -A half tau {r_dn[2]*1e3:.1f} ms (R2 {r_dn[0]:.3f})'
        print(line)
        figs.append((tm, ax_i, amp, T, dly, tau, gain, off, w))
    if a.plot and figs:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(len(figs), 1, figsize=(7, 2.2 * len(figs)))
        axs = np.atleast_1d(axs)
        for k, (tm, ax_i, amp, T, dly, tau, gain, off, w) in enumerate(figs):
            y, u = signals(ax_i)
            ts = tt[w] - tm
            axs[k].plot(ts, u[w], 'b-.', lw=1, label='allocated')
            axs[k].plot(ts, y[w], 'k:', lw=1.4, label='measured')
            axs[k].plot(ts, gain * filtfilt(bb, aa, lag(u, tau, dly))[w] + off, 'r-', lw=0.8,
                        label=f'model ({dly*1e3:.0f} ms + {tau*1e3:.1f} ms)')
            axs[k].set_ylabel(['$J_x\\dot p$ [N m]', '$J_y\\dot q$ [N m]', '$J_z\\dot r$ [N m]', '$T$ [N]'][ax_i])
            axs[k].legend(fontsize=7, loc='upper right')
            axs[k].grid(True, ls=':')
        axs[-1].set_xlabel('t - step start [s]')
        fig.tight_layout()
        fig.savefig(a.plot, dpi=150)
        print('figure:', a.plot)
