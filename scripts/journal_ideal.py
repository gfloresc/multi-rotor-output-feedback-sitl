#!/usr/bin/env python3
"""Journal v2, Sec. V-A: the controller on the ideal model of the paper (host simulator, plant=ideal).

Model (1), (3) with the exact rigid-body dynamics in Euler coordinates, ideal actuators, exact samples of p and
Theta, disturbances (35) with s = 1 and the S1 reference, started on the reference with the position EHGO at the
true velocity. The controller is the PX4 module's BlfCore.cpp with the gains and bounds of the final campaign
(results/journal_ideal/blf_params_4063.txt); the implementation safeguards that are not part of the theory are off:
linear command filter (23), no safe extension (alpha as in (13)), no thrust floor, tilt or T_max limit, motor model
of the observer inputs off. Controller and observers at 10 kHz (approximating the continuous-time design).

Outputs (results/journal_ideal/): ideal_disturbances.pdf/.png (Fig.), summary.json, sweep.md (epsilon_alpha,
epsilon_beta scaled by f with c fixed, omega_f scaled by w: item 2 of Theorem 1).
usage: scripts/journal_ideal.py  (builds sim_host/blf_sim first)
"""
import json
import os
import subprocess

import numpy as np

import final_figures_v6 as ff          # rcParams, line code
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT

OUT = os.path.join(ROOT, 'results', 'journal_ideal')
TMP = os.path.join(ROOT, 'sim_host', 'out')
SIM = os.path.join(ROOT, 'sim_host', 'blf_sim')
LP = np.array([0.2, 1.0, 1.1])
MV = np.array([1.0, 2.5, 1.4])
LT = np.array([1.4, 1.4, 2.1])
B = np.array([0.99855, 2.24082, 0.92287])
TEXTW = 7.16
IDEAL = dict(plant='ideal', ic='ref', tau_mot=0, tau_mot_yaw=0, vmax=0, amax='0,0,0', safe_ext=0, u3=-0.5, tilt=89,
             Tmax=1000, Ts=1e-4, Tsp=1e-4, dt=1e-5, tf=6.0)


def params():
    P = {}
    for line in open(os.path.join(OUT, 'blf_params_4063.txt')):
        if not line.startswith('#'):
            k, v = line.split()
            P[k] = float(v)
    return P


def sim_args(P, **over):
    v3 = lambda *ks: ','.join(f'{P[k]:.8g}' for k in ks)
    a = dict(m=P['BLF_MASS'], J=v3('BLF_JXX', 'BLF_JYY', 'BLF_JZZ'), lp=v3('BLF_LP_X', 'BLF_LP_Y', 'BLF_LP_Z'),
             mv=v3('BLF_MV_X', 'BLF_MV_Y', 'BLF_MV_Z'), lT=v3('BLF_LT_R', 'BLF_LT_P', 'BLF_LT_Y'),
             k=v3('BLF_K_X', 'BLF_K_Y', 'BLF_K_Z'), sig=v3('BLF_SIG_X', 'BLF_SIG_Y', 'BLF_SIG_Z'),
             kap=v3('BLF_KAP_R', 'BLF_KAP_P', 'BLF_KAP_Y'), mu=v3('BLF_MU_R', 'BLF_MU_P', 'BLF_MU_Y'),
             wf=P['BLF_WF'], wf_yaw=P['BLF_WF_YAW'], eps_a=P['BLF_EPS_A'], eps_b=P['BLF_EPS_B'],
             abar=v3('BLF_A1', 'BLF_A2', 'BLF_A3'), bbar=v3('BLF_B1', 'BLF_B2', 'BLF_B3'), Dsat=P['BLF_DSAT'],
             vprio=int(P['BLF_SAT_VPRIO']), ppred=int(P['BLF_PPRED']), exact_map=int(P['BLF_EXACT_MAP']),
             exmap_f=int(P['BLF_EXMAP_F']), xi_barrier=int(P['BLF_XI_BARRIER']), b=v3('BLF_B_X', 'BLF_B_Y', 'BLF_B_Z'),
             gam=v3('BLF_GAM_X', 'BLF_GAM_Y', 'BLF_GAM_Z'), sigb=v3('BLF_SIGB_X', 'BLF_SIGB_Y', 'BLF_SIGB_Z'),
             comp=int(P['BLF_COMP']), of=int(P['BLF_OF']), tilt_meas_yaw=int(P['BLF_TILT_MEASYAW']))
    a.update(IDEAL)
    a.update(over)
    return [SIM] + [f'{k}={v}' for k, v in a.items()]


def run(P, **over):
    out = subprocess.run(sim_args(P, **over), capture_output=True, text=True, check=True).stdout
    return json.loads(out)


def load(csv):
    d = np.genfromtxt(csv, delimiter=',', names=True)
    V = lambda k: np.c_[d[k + '1'], d[k + '2'], d[k + '3']]
    return d, V


def checks(csv):
    d, V = load(csv)
    t = d['t']
    deg = lambda x: float(np.degrees(np.abs(x).max()))
    eDv = np.linalg.norm(V('Dvh') - V('Dv'), axis=1)
    eDU = np.linalg.norm(V('DUh') - V('DU'), axis=1)
    pulse = (t >= 3.0) & (t < 4.5)
    after = t >= 0.5
    return dict(
        r_ep=(np.abs(V('ep')).max(0) / LP).round(3).tolist(), r_ev=(np.abs(V('ev')).max(0) / MV).round(3).tolist(),
        r_xi=(np.abs(V('xi')).max(0) / B).round(3).tolist(), r_eT=(np.abs(V('eT')).max(0) / LT).round(4).tolist(),
        max_theta_deg=deg(d['th2']), max_theta_d_deg=deg(d['thd2']), max_theta_f_deg=deg(d['thf2']),
        max_eta2_deg=deg(d['eT2']), max_phi_deg=deg(d['th1']),
        mis_t0=float(d['mis'][0]), mis_max_0_05=float(d['mis'][t < 0.5].max()), mis_max=float(d['mis'].max()),
        sat_share=float(np.mean(d['flags'] != 0)),
        dU_err_median=float(np.median(eDU[after])), dU_err_max=float(eDU[after].max()),
        dv_err_median=float(np.median(eDv[after & ~pulse])), dv_err_max_outside_pulse=float(eDv[after & ~pulse].max()),
        dv_err_max_pulse=float(eDv[pulse].max()))


def fig_disturbances(csv, name):
    d, V = load(csv)
    t = d['t']
    fig, ax = plt.subplots(3, 2, figsize=(TEXTW, 2.7), sharex=True)
    for j, (true, est, sym, unit) in enumerate([('Dv', 'Dvh', r'\Delta^v', r'\mathrm{m/s^2}'),
                                                 ('DU', 'DUh', r'\Delta^\Upsilon', r'\mathrm{rad/s^2}')]):
        for i in range(3):
            a = ax[i, j]
            D, Dh = V(true)[:, i], V(est)[:, i]
            a.plot(t, D, **ff.RF, label='Injected')
            a.plot(t, Dh, **ff.ST, label='Estimate')
            a.set_ylabel(r'$%s_%d\,[%s]$' % (sym, i + 1, unit), labelpad=1)
            a.set_xlim(0.0, 6.0)
            lo, hi = min(D.min(), np.percentile(Dh, 0.5)), max(D.max(), np.percentile(Dh, 99.5))
            pad = 0.12 * (hi - lo) + 0.1
            a.set_ylim(lo - pad, hi + pad)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=1)
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=2, fontsize=7, handlelength=2.6, bbox_to_anchor=(0.5, -0.01))
    fig.tight_layout(rect=(0, 0.05, 1, 1), h_pad=0.3, w_pad=0.8)
    for ext, kw in (('pdf', {}), ('png', dict(dpi=200))):
        fig.savefig(os.path.join(OUT, f'{name}.{ext}'), bbox_inches='tight', pad_inches=0.015, **kw)
    plt.close(fig)


def main():
    subprocess.run(['bash', os.path.join(ROOT, 'sim_host', 'build.sh')], check=True, capture_output=True)
    os.makedirs(TMP, exist_ok=True)
    P = params()
    csv = os.path.join(TMP, 'ideal_nominal.csv')
    nominal = run(P, csv=csv, csv_every=10)
    summary = dict(config=IDEAL, nominal=dict(rms_ep_mm=1e3 * nominal['rms_ep'], max_ep_mm=1e3 * nominal['max_ep_all'],
                                              ok=nominal['ok'], **checks(csv)))
    fig_disturbances(csv, 'ideal_disturbances')

    rows = []
    for f in (1.0, 0.5, 0.25, 0.125):
        for w in (1, 2, 4):
            r = run(P, eps_a=P['BLF_EPS_A'] * f, eps_b=P['BLF_EPS_B'] * f, wf=P['BLF_WF'] * w, wf_yaw=P['BLF_WF_YAW'] * w)
            rows.append(dict(f=f, w=w, ok=r['ok'], rms_ep_mm=round(1e3 * r['rms_ep'], 1),
                             max_ep_mm=round(1e3 * r['max_ep_all'], 1), r_ev=r['r_ev'], sat=r['sat_any']))
    summary['sweep'] = rows
    json.dump(summary, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)
    with open(os.path.join(OUT, 'sweep.md'), 'w') as fo:
        fo.write('RMS of ||e^p|| over t in (1, 6] s [mm] (max ||e^p|| over [0, 6] s), ideal model, s = 1;\n'
                 'epsilon_alpha, epsilon_beta scaled by f, omega_f (roll/pitch and yaw) scaled by w\n\n')
        fo.write('| f \\ w | 1 | 2 | 4 |\n|---|---|---|---|\n')
        for f in (1.0, 0.5, 0.25, 0.125):
            c = [r for r in rows if r['f'] == f]
            fo.write(f'| {f} | ' + ' | '.join(f"{r['rms_ep_mm']:.1f} ({r['max_ep_mm']:.0f})" for r in c) + ' |\n')
    print(json.dumps(summary['nominal'], indent=1))
    print(open(os.path.join(OUT, 'sweep.md')).read())


if __name__ == '__main__':
    main()
