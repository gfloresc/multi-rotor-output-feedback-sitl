#!/usr/bin/env python3
"""A-posteriori checks of the hypotheses of Theorem 1 (journal/v2/OFQ_journal_v2.tex) on every xi-law run of the final
campaign (airframe 4063 + sigma^b_z = sigma_z): S1 (S1_J2_*), S3 (S3J2, S3J2gust) and the model-error test (MEJ2_*),
with and without compensation.

1. Validity of the Euler parametrization (condition (30), l^Theta_2 + bar theta^d < pi/2, not met by the gains:
   l^Theta_2 = 1.4 rad with a 70 deg tilt limit): max |theta| (measured pitch), max |theta^d| (raw pitch setpoint of the
   allocation), max |theta_f| (command filter) and max |eta_2| = max |theta - theta_f| per run, over the evaluation
   window t in [0, 6] s and over the whole scenario segment (helix, braking and hold).
2. Initial thrust misalignment ||(R_d - R) e_z|| = ||-u/||u|| - R(Theta) e_z|| (u after the saturations, Theta
   measured) over t in [0, 0.5] s for S1 on the nominal vehicle and for the lost S1/helix runs with mass x0.8.

Run classes as in PAPER_VS_IMPLEMENTATION.md Sec. 6: within bounds = r_max <= 1, lost = r_max > 5 (r_max = largest of
max|e|/bound over [0, 6] s of e_p, e_v, e_Theta and xi_hat, bounds of the log).

3. Share of time with each implementation-only safeguard active (safe extension, eta clamp, saturations of the
   disturbance estimates, u_3 floor, tilt, T_max, torque/allocator, rate and acceleration limits of the filter).

Outputs: results/journal_checks/{euler_runs.csv, euler.md, misalignment.csv, misalignment.md, safeguards.md}

usage: journal_checks.py
"""
import csv
import json
import os

import numpy as np

from diag_barrier_exit import scenario
from paths import ROOT
from ulog_tools import vec

OUT = os.path.join(ROOT, 'results', 'journal_checks')
CASES = ['nominal', 'm080', 'm130', 'j080', 'j120', 'm130j120']
CTRL = {'11': 'BLF paper', '01': 'BLF COMP=0'}
HALF_PI = 0.5 * np.pi


def res(name):
    return json.load(open(os.path.join(ROOT, 'results', name)))


def runs():
    """(group, scenario label, controller, metrics entry) of every xi-law run of the final campaign"""
    out = []
    for sc in ('1.00', '0.30'):
        for sfx in ('', '_b'):
            for v in res(f'S1_J2_scale{sc}{sfx}_summary.json')['variants']:
                out += [('S1', f'S1 scale {float(sc):.1f}', CTRL[v['variant']], m) for m in v['metrics']]
    for tag in ('S3J2', 'S3J2gust'):
        out += [('S3', f"{r['case']}, {r['wind']}", r['controller'], r) for r in res(f'{tag}_runs.json')['rows']]
    for c in CASES:
        for v in res(f'MEJ2_{c}_S1_blf_summary.json')['variants']:
            out += [('model error', f'{c}, S1 scale 1.0', CTRL[v['variant']], m) for m in v['metrics']]
        out += [('model error', f"{c}, {r['case']}", r['controller'], r) for r in res(f'MEJ2_{c}_S3_runs.json')['rows']]
    return out


def log_path(m):
    log = m['log'].split('@')[0]
    return log if os.path.isabs(log) else os.path.join(ROOT, log)


def r_max(m):
    return float(max(m['r_ep'] + m['r_ev'] + m['r_eT'] + m.get('r_xi', [])))


def misalignment(S, t):
    u = vec(S, 'u').astype(float)
    th = vec(S, 'theta').astype(float)
    rd3 = -u / np.linalg.norm(u, axis=1)[:, None]
    ph, tt = th[:, 0], th[:, 1]
    r3 = np.column_stack([np.cos(ph) * np.sin(tt) * np.cos(th[:, 2]) + np.sin(ph) * np.sin(th[:, 2]),
                          np.cos(ph) * np.sin(tt) * np.sin(th[:, 2]) - np.sin(ph) * np.cos(th[:, 2]),
                          np.cos(ph) * np.cos(tt)])
    return np.linalg.norm(rd3 - r3, axis=1)


SAFE = [('alpha_held', r'$\vert\varepsilon_i\vert>l^p_i/\sqrt3$ ($\alpha_i$ held)'),
        ('eps_ext', r'$\vert\varepsilon_i\vert>0.9\,l^p_i$'), ('xi_ext', r'$\vert\hat\xi_i\vert>0.9\,b_i$'),
        ('eta_clamp', r'$\vert\eta_i\vert>0.995\,l^\Theta_i$'), ('dsat', r'$\vert\hat\Delta\vert$ at $M=60$'),
        ('u3', r'$u_3$ floor'), ('tilt', 'tilt limit'), ('tmax', r'$T_{\max}$'),
        ('tq', 'torque/allocator saturation'), ('flt_v', 'filter rate limit'), ('flt_a', 'filter accel. limit')]


def safeguards(S, P, w):
    """share of t in [0, 6] s with each implementation-only safeguard active (any axis)"""
    ax = 'XYZ'
    lp = np.array([P[f'BLF_LP_{a}'] for a in ax])
    b = np.array([P[f'BLF_B_{a}'] for a in ax])
    lT = np.array([P['BLF_LT_R'], P['BLF_LT_P'], P['BLF_LT_Y']])
    ep, xi, eta = (np.abs(vec(S, k)[w]).astype(float) for k in ('e_p', 'xi_hat', 'e_theta'))
    sf = S['sat_flags'][w].astype(np.int64)
    bit = lambda m: (sf & m) != 0
    wf = np.array([P['BLF_WF'], P['BLF_WF'], P['BLF_WF_YAW']])
    am = np.array([P['BLF_FLT_AMAX_RP'], P['BLF_FLT_AMAX_RP'], P['BLF_FLT_AMAX_Y']])
    vc = 0.5 * wf * np.abs(vec(S, 'theta_d')[w] - vec(S, 'theta_f')[w]).astype(float)
    dd = np.abs(vec(S, 'ddtheta_f')[w]).astype(float)
    act = dict(alpha_held=(ep > lp / np.sqrt(3)).any(1), eps_ext=(ep > 0.9 * lp).any(1), xi_ext=(xi > 0.9 * b).any(1),
               eta_clamp=(eta > 0.995 * lT).any(1), dsat=bit(0x3f << 9), u3=bit(1 << 15), tilt=bit(1 << 16),
               tmax=bit(1 << 17), tq=bit((1 << 18) | (0x3f << 19)), flt_v=(vc > P['BLF_FLT_VMAX']).any(1),
               flt_a=(dd >= 0.999 * am).any(1))
    return {f'sg_{k}': float(np.mean(v)) for k, v in act.items()}


def main():
    os.makedirs(OUT, exist_ok=True)
    rows, mis = [], []
    for group, label, ctrl, m in runs():
        S, P = scenario(log_path(m), int(m.get('seg', 0)))
        t = S['t_scen'].astype(float)
        full = t >= 0
        w = full & (t <= 6.0)
        th, thd, thf = S['theta[1]'].astype(float), S['theta_d[1]'].astype(float), S['theta_f[1]'].astype(float)
        eta2 = th - thf
        rm = r_max(m)
        row = dict(group=group, scenario=label, controller=ctrl, seed=m.get('seed'), log=m['log'], rms_mm=1e3 * m['rms_ep'],
                   r_max=rm, within=int(rm <= 1.0), lost=int(rm > 5.0), lT2=float(P['BLF_LT_P']))
        for key, x in (('theta', th), ('theta_d', thd), ('theta_f', thf), ('eta2', eta2)):
            row[f'{key}_w'] = float(np.abs(x[w]).max())
            row[f'{key}_full'] = float(np.abs(x[full]).max())
        row['t_end'] = float(t[full].max())
        row.update(safeguards(S, P, w))
        rows.append(row)
        light_lost = label.startswith('m080') and rm > 5.0
        if (label.startswith('S1 scale') or label == 'nominal, S1 scale 1.0') or light_lost:
            i = full & (t <= 0.5)
            d = misalignment({k: v[i] for k, v in S.items()}, t[i])
            k = int(np.argmax(d))
            mis.append(dict(scenario=label, controller=ctrl, seed=m.get('seed'), lost=int(rm > 5.0), r_max=rm,
                            d0=float(d[0]), dmax=float(d[k]), t_dmax=float(t[i][k]), d05=float(d[-1]),
                            ang_max_deg=float(np.degrees(2 * np.arcsin(min(1.0, d[k] / 2)))),
                            tilt_d0_deg=float(np.degrees(np.arccos(np.clip(-vec(S, 'u')[i][0, 2] / np.linalg.norm(vec(S, 'u')[i][0]), -1, 1))))))
        print(f"{group:11s} {label:32s} {ctrl:10s} r_max {rm:7.2f}  |theta| {np.degrees(row['theta_full']):6.1f} deg"
              f"  |theta_d| {np.degrees(row['theta_d_full']):6.1f}  |theta_f| {np.degrees(row['theta_f_full']):6.1f}"
              f"  |eta2| {row['eta2_full']:.3f} rad")
    for name, data in (('euler_runs.csv', rows), ('misalignment.csv', mis)):
        with open(os.path.join(OUT, name), 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=list(data[0].keys()))
            wr.writeheader()
            wr.writerows(data)
    write_md(rows, mis)


def deg(x):
    return f'{np.degrees(x):.1f}'


def write_md(rows, mis):
    md = ['# Validity of the Euler parametrization (a posteriori)', '',
          'Every xi-law run of the final campaign (4063 + c2), with and without compensation. Maxima of the pitch',
          'channel in degrees: measured $\\theta$, raw setpoint $\\theta^d$, filtered $\\theta_f$ and $\\eta_2=\\theta-\\theta_f$',
          f'(bound $l^\\Theta_2$ = {np.degrees(rows[0]["lT2"]):.1f} deg); window $t\\in[0,6]$ s / whole scenario segment',
          '(helix, braking and hold). Margin = 90 deg minus the largest $|\\theta|$ over the segment.', '',
          '| group | runs | within bounds | lost | max $\\vert\\theta\\vert$ | max $\\vert\\theta^d\\vert$ | max $\\vert\\theta_f\\vert$ | max $\\vert\\eta_2\\vert$ | margin to 90 deg |',
          '|---|---|---|---|---|---|---|---|---|']
    groups = [('S1, all runs', lambda r: r['group'] == 'S1'),
              ('S3, all runs', lambda r: r['group'] == 'S3'),
              ('model error, all runs', lambda r: r['group'] == 'model error'),
              ('all, within every bound', lambda r: r['within']),
              ('all, out of bounds, not lost', lambda r: not r['within'] and not r['lost']),
              ('all, lost (mass x0.8)', lambda r: r['lost'])]
    for name, sel in groups:
        R = [r for r in rows if sel(r)]
        if not R:
            continue
        mx = lambda k: max(r[k] for r in R)
        md.append(f"| {name} | {len(R)} | {sum(r['within'] for r in R)} | {sum(r['lost'] for r in R)} | "
                  f"{deg(mx('theta_w'))} / {deg(mx('theta_full'))} | {deg(mx('theta_d_w'))} / {deg(mx('theta_d_full'))} | "
                  f"{deg(mx('theta_f_w'))} / {deg(mx('theta_f_full'))} | {deg(mx('eta2_w'))} / {deg(mx('eta2_full'))} | "
                  f"{90 - np.degrees(mx('theta_full')):.1f} |")
    md += ['', 'Per scenario (all runs of the cell, max over the cell, whole segment, deg):', '',
           '| group | scenario | controller | runs | lost | $\\vert\\theta\\vert$ | $\\vert\\theta^d\\vert$ | $\\vert\\theta_f\\vert$ | $\\vert\\eta_2\\vert$ |',
           '|---|---|---|---|---|---|---|---|---|']
    keys = []
    for r in rows:
        k = (r['group'], r['scenario'], r['controller'])
        if k not in keys:
            keys.append(k)
    for k in keys:
        R = [r for r in rows if (r['group'], r['scenario'], r['controller']) == k]
        mx = lambda f: max(r[f] for r in R)
        md.append(f"| {k[0]} | {k[1]} | {k[2]} | {len(R)} | {sum(r['lost'] for r in R)} | {deg(mx('theta_full'))} | "
                  f"{deg(mx('theta_d_full'))} | {deg(mx('theta_f_full'))} | {deg(mx('eta2_full'))} |")
    open(os.path.join(OUT, 'euler.md'), 'w').write('\n'.join(md) + '\n')

    md = ['# Activity of the implementation-only safeguards', '',
          'Share of $t\\in[0,6]$ s (any axis) with each safeguard active: median over the runs of the class [max]',
          '(xi law, final configuration, with and without compensation).', '',
          '| class | runs | ' + ' | '.join(lab for _, lab in SAFE) + ' |', '|---|---|' + '---|' * len(SAFE)]
    for name, sel in [('S1 scale 1.0, compensation', lambda r: r['scenario'] == 'S1 scale 1.0' and r['controller'] == 'BLF paper'),
                      ('S1 scale 0.3, compensation', lambda r: r['scenario'] == 'S1 scale 0.3' and r['controller'] == 'BLF paper'),
                      ('S1, no compensation', lambda r: r['group'] == 'S1' and r['controller'] == 'BLF COMP=0'),
                      ('S3 hover', lambda r: r['group'] == 'S3' and r['scenario'].startswith('hover')),
                      ('S3 helix', lambda r: r['group'] == 'S3' and r['scenario'].startswith('helix')),
                      ('model error, within bounds', lambda r: r['group'] == 'model error' and r['within']),
                      ('model error, lost', lambda r: r['lost'])]:
        R = [r for r in rows if sel(r)]
        cells = [f"{100 * np.median([r['sg_' + k] for r in R]):.1f} [{100 * max(r['sg_' + k] for r in R):.1f}]" for k, _ in SAFE]
        md.append(f'| {name} | {len(R)} | ' + ' | '.join(cells) + ' |')
    open(os.path.join(OUT, 'safeguards.md'), 'w').write('\n'.join(md) + '\n')

    md = ['# Initial thrust misalignment', '',
          '$\\Vert(R_d-R)e_z\\Vert=\\Vert -u/\\Vert u\\Vert-R(\\Theta)e_z\\Vert$ over $t\\in[0,0.5]$ s ($u$ after the saturations,',
          '$\\Theta$ measured); angle = $2\\arcsin(\\Vert\\cdot\\Vert/2)$; tilt of $R_d(0)e_z$ = commanded tilt at $t=0$.', '',
          '| scenario | controller | seed | lost | at $t=0$ | max (angle) | at $t$ [s] | at $t=0.5$ s | commanded tilt at $t=0$ |',
          '|---|---|---|---|---|---|---|---|---|']
    for r in mis:
        md.append(f"| {r['scenario']} | {r['controller']} | {r['seed']} | {r['lost']} | {r['d0']:.3f} | "
                  f"{r['dmax']:.3f} ({r['ang_max_deg']:.0f} deg) | {r['t_dmax']:.3f} | {r['d05']:.3f} | {r['tilt_d0_deg']:.0f} deg |")
    md += ['', 'Summary (median [min, max] of the max over [0, 0.5] s):', '']
    for name, sel in (('S1 nominal vehicle, all', lambda r: not r['scenario'].startswith('m080')),
                      ('mass x0.8, lost', lambda r: r['scenario'].startswith('m080'))):
        for c in ('BLF paper', 'BLF COMP=0'):
            v = np.array([r['dmax'] for r in mis if sel(r) and r['controller'] == c])
            v0 = np.array([r['d0'] for r in mis if sel(r) and r['controller'] == c])
            if len(v):
                md.append(f'- {name}, {c}: {len(v)} runs, max {np.median(v):.3f} [{v.min():.3f}, {v.max():.3f}], '
                          f'at t = 0 {np.median(v0):.3f} [{v0.min():.3f}, {v0.max():.3f}]')
    open(os.path.join(OUT, 'misalignment.md'), 'w').write('\n'.join(md) + '\n')


if __name__ == '__main__':
    main()
