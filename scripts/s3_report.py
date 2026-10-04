#!/usr/bin/env python3
"""S3 (wind) table and figures from results/S3_runs.json (scripts/run_S3.py), in the plotting style of the paper's Python simulation.

Table (results/S3_table.{md,csv}, results/paper_figures/S3/table_S3.tex): per controller, case and wind profile,
median [min, max] over the repeats of RMS |e_p| (t > 1 s), worst bound ratio (median, max, component), actuator
saturation, repeats that lost control (bound ratio > 5), and for the BLF the estimate Dv_hat_2 against the applied
lateral aerodynamic acceleration (mean of the applied one, mean and RMS error, correlation).
Figures (results/paper_figures/S3/, PDF + PNG): errors with the bounds under 6 m/s + gusts (hover, helix), 3D helix
under wind (9 m/s, 6 m/s + gusts), Dv_hat vs aerodynamic acceleration of the BLF (paper), 6 m/s + gusts.
"""
import csv
import json
import os

import numpy as np

import paper_figures as pf   # plots.py style (via postprocess), save()
import postprocess as pp
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from ulog_tools import load, vec

OUT = os.path.join(ROOT, 'results', 'paper_figures', 'S3')
CTRLS = ['BLF paper', 'BLF COMP=0', 'PX4 tuned']
LABEL = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': r'BLF, COMP$=0$', 'PX4 tuned': 'PX4 tuned'}
STYLE = {'BLF paper': pf.ST, 'BLF COMP=0': dict(color='g', ls='--', lw=1.0), 'PX4 tuned': pf.PX}
WINDS = ['3 m/s', '6 m/s', '9 m/s', '6 m/s + gusts']
RATIO = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']
LOST = 5.0


RUNS = os.path.join(ROOT, 'results', 'S3_runs.json')


def rows():
    return json.load(open(RUNS))['rows']


def group(R, ctrl, case, wind):
    return [m for m in R if m['controller'] == ctrl and m['case'] == case and m['wind'] == wind]


def median_run(R, ctrl, case, wind):
    ms = [m for m in group(R, ctrl, case, wind) if m.get('ok')]
    if not ms:
        return None
    m = ms[int(np.argsort([x['rms_ep'] for x in ms])[len(ms) // 2])]
    log = m['log'] if os.path.isabs(m['log']) else os.path.join(ROOT, m['log'])
    b, P = pp.scenario(log, seg=m['seg'])
    return b, P, m, log


def table(R):
    out_rows = []
    for case in ['hover', 'helix']:
        for wind in WINDS:
            for ctrl in CTRLS:
                ms = group(R, ctrl, case, wind)
                ok = [m for m in ms if m.get('ok')]
                lost = sum(1 for m in ms if (not m.get('ok')) or m.get('r_max', 0) > LOST)
                if not ok:
                    continue
                ratios = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ok])
                k = int(np.argmax(ratios.max(0)))
                r = dict(case=case, wind=wind, controller=ctrl, n=len(ms), lost=lost,
                         rms=[m['rms_ep'] * 1e3 for m in ok], rmax=[m['r_max'] for m in ok], worst=RATIO[k],
                         sat=[m['sat_act'] * 100 for m in ok])
                if ctrl.startswith('BLF') and 'dvhat_err_rms' in ok[0]:
                    r['aero_y'] = [m['aero_acc_mean'][1] for m in ok]
                    r['err_mean_y'] = [m['dvhat_err_mean'][1] for m in ok]
                    r['err_rms_y'] = [m['dvhat_err_rms'][1] for m in ok]
                    r['corr_y'] = [m.get('dvhat_corr_y', np.nan) for m in ok]
                out_rows.append(r)
    med = lambda x, f='{:.0f}': f'{f.format(np.median(x))} [{f.format(np.min(x))}, {f.format(np.max(x))}]'
    lines = ['| case | wind | controller | RMS \\|e_p\\| [mm] | worst bound ratio (median, max) | actuator sat. [%] | lost control '
             '| applied lateral aero acc. [m/s^2] | Dv_hat_2 error mean / RMS [m/s^2] | corr(Dv_hat_2, applied) |',
             '|' + '---|' * 10]
    for r in out_rows:
        dv = (f"{np.median(r['aero_y']):.2f}", f"{np.median(r['err_mean_y']):+.2f} / {np.median(r['err_rms_y']):.2f}",
              f"{np.nanmedian(r['corr_y']):.2f}") if 'aero_y' in r else ('', '', '')
        lines.append(f"| {r['case']} | {r['wind']} | {r['controller']} | {med(r['rms'])} | {np.median(r['rmax']):.2f}, {max(r['rmax']):.2f} "
                     f"({r['worst']}) | {np.median(r['sat']):.0f} | {r['lost']} of {r['n']} | {dv[0]} | {dv[1]} | {dv[2]} |")
    md = '\n'.join(lines)
    open(os.path.join(ROOT, 'results', 'S3_table.md'), 'w').write(md + '\n')
    with open(os.path.join(ROOT, 'results', 'S3_table.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'wind', 'controller', 'n', 'lost', 'rms_med_mm', 'rms_min_mm', 'rms_max_mm', 'rmax_med', 'rmax_max',
                    'worst', 'sat_med_pct', 'aero_acc_y_med', 'dvhat_err_mean_y_med', 'dvhat_err_rms_y_med', 'corr_y_med'])
        for r in out_rows:
            w.writerow([r['case'], r['wind'], r['controller'], r['n'], r['lost'], np.median(r['rms']), min(r['rms']), max(r['rms']),
                        np.median(r['rmax']), max(r['rmax']), r['worst'], np.median(r['sat']),
                        np.median(r['aero_y']) if 'aero_y' in r else '', np.median(r['err_mean_y']) if 'aero_y' in r else '',
                        np.median(r['err_rms_y']) if 'aero_y' in r else '', np.nanmedian(r['corr_y']) if 'aero_y' in r else ''])
    # LaTeX
    tl = [r'% S3: wind (physical model of the BlfWrenchSystem plugin), lateral to the helix; same gains as S1/S2; 3 repeats:',
          r'% median [min, max] of RMS |e_p| (t > 1 s), worst bound ratio median (max), actuator saturation, repeats that lost',
          r'% control. Generated by scripts/s3_report.py.',
          r'\begin{tabular}{lllrrrr}', r'\toprule',
          r'Case & Wind & Controller & RMS $\|e_p\|$ [mm] & Worst ratio & Saturation [\%] & Losses \\', r'\midrule']
    lab = {'BLF paper': 'BLF (paper)', 'BLF COMP=0': r'BLF, COMP$=0$', 'PX4 tuned': 'PX4 tuned'}
    case_l = {'hover': 'Hover', 'helix': 'Helix'}
    wind_l = {'3 m/s': '3 m/s', '6 m/s': '6 m/s', '9 m/s': '9 m/s', '6 m/s + gusts': u'6 m/s + gusts'}
    prev = None
    for r in out_rows:
        if prev is not None and (r['case'], r['wind']) != prev:
            tl.append(r'\addlinespace')
        prev = (r['case'], r['wind'])
        rm = (r'\textbf{%.2f}' if max(r['rmax']) > 1 else '%.2f') % np.median(r['rmax']) + ' (%.2f)' % max(r['rmax'])
        tl.append(f"{case_l[r['case']]} & {wind_l[r['wind']]} & {lab[r['controller']]} & {med(r['rms'])} & {rm} & {np.median(r['sat']):.0f} & {r['lost']}/{r['n']} \\\\")
    tl += [r'\bottomrule', r'\end{tabular}']
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'table_S3.tex'), 'w').write('\n'.join(tl) + '\n')
    return md


def errors(R, case, wind, name):
    fig, ax = plt.subplots(3, 3, figsize=(7.2, 5.2), sharex=True)
    data = [('e_p', pf.LP, r'e^p_%d\,[\mathrm{m}]'), ('e_v', pf.MV, r'e^v_%d\,[\mathrm{m/s}]'), ('e_theta', pf.LT, r'e^\Theta_%d\,[\mathrm{rad}]')]
    runs = {c: median_run(R, c, case, wind) for c in CTRLS}
    for j, (f, B, lab) in enumerate(data):
        for i in range(3):
            a = ax[i, j]
            ymax = B[i]
            for c in CTRLS:
                if runs[c] is None:
                    continue
                b = runs[c][0]
                E = vec(b, f)[:, i]
                a.plot(b['t_scen'], E, **STYLE[c], label=LABEL[c])
                ymax = max(ymax, np.max(np.abs(E)))
            a.axhline(B[i], **pf.RF, label='Bound')
            a.axhline(-B[i], **pf.RF)
            if j == 0 and i == 0 and pf.LP_REF is not None and abs(pf.LP_REF - B[0]) > 1e-6:
                a.axhline(pf.LP_REF, color='0.45', ls=':', lw=0.9, label='Paper bound')
                a.axhline(-pf.LP_REF, color='0.45', ls=':', lw=0.9)
            a.set_ylabel('$' + lab % (i + 1) + '$')
            a.set_xlim(0.0, 6.0)
            a.set_ylim(-1.3 * min(ymax, 4 * B[i]), 1.3 * min(ymax, 4 * B[i]))
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$')
    ax[0, 0].legend(loc='lower right', fontsize=6)
    fig.tight_layout()
    pf.save(fig, OUT, name)


def helix3d(R):
    fig = plt.figure(figsize=(7.2, 3.4))
    for n, wind in enumerate(['9 m/s', '6 m/s + gusts']):
        a = fig.add_subplot(1, 2, n + 1, projection='3d')
        ref = False
        for c in CTRLS:
            run = median_run(R, c, 'helix', wind)
            if run is None:
                continue
            b = run[0]
            pd, p = vec(b, 'p_d'), vec(b, 'p_meas')
            p0 = pd[0].copy()
            pd, p = pd - p0, p - p0
            if not ref:
                a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **pf.RF, label=r'$p^d$')
                ref = True
            a.plot(p[:, 0], p[:, 1], -p[:, 2], **STYLE[c], label=LABEL[c])
        a.set_xlabel(r'$x\,[\mathrm{m}]$')
        a.set_ylabel(r'$y\,[\mathrm{m}]$')
        a.set_zlabel(r'$-z\,[\mathrm{m}]$')
        a.set_title(('wind 9 m/s' if wind == '9 m/s' else r'wind 6 m/s + gusts') + r' ($+y$)', fontsize=9)
        a.legend(fontsize=6)
        a.set_box_aspect(None, zoom=0.86)
    fig.subplots_adjust(left=0.0, right=0.97, bottom=0.02, top=0.91, wspace=0.05)
    pf.save(fig, OUT, 'helix3d_wind')


def run_by_rank(R, ctrl, case, wind, rank='median'):
    ms = [m for m in group(R, ctrl, case, wind) if m.get('ok')]
    if not ms:
        return None
    order = np.argsort([x['rms_ep'] for x in ms])
    m = ms[int(order[len(ms) // 2] if rank == 'median' else order[0])]
    log = m['log'] if os.path.isabs(m['log']) else os.path.join(ROOT, m['log'])
    b, P = pp.scenario(log, seg=m['seg'])
    return b, P, m, log


def dvhat_vs_wind(R):
    """Dv_hat of the BLF (paper) vs the applied aerodynamic acceleration: hover 6 m/s + gusts (median run), helix
    9 m/s (median run), helix 6 m/s + gusts (the run without loss of control: 2 of 3 lost it)."""
    lost_gusts = any(m.get('r_max', 0) > LOST or not m.get('ok') for m in group(R, 'BLF paper', 'helix', '6 m/s + gusts'))
    cols = [('hover', '6 m/s + gusts', 'median', r'hover, 6 m/s + gusts'),
            ('helix', '9 m/s', 'median', r'helix, 9 m/s'),
            ('helix', '6 m/s + gusts', 'best' if lost_gusts else 'median',
             r'helix, 6 m/s + gusts' + ('$^*$' if lost_gusts else ''))]
    fig, ax = plt.subplots(3, 3, figsize=(7.2, 5.2), sharex=True)
    for j, (case, wind, rank, title) in enumerate(cols):
        run = run_by_rank(R, 'BLF paper', case, wind, rank)
        if run is None:
            continue
        b, P, m, log = run
        aero = load(log, ['blf_aero'])['blf_aero']
        t = b['t_scen']
        acc = np.column_stack([np.interp(b['t'], aero['t'], aero[f'force_ned[{k}]']) for k in range(3)]) / P.get('BLF_MASS', 2.0643)
        dvh = vec(b, 'dv_hat')
        for i in range(3):
            a = ax[i, j]
            a.plot(t, acc[:, i], **pf.RF, label=r'$F_{\mathrm{aero}}/m$')
            a.plot(t, dvh[:, i], **pf.ST, label=r'$\hat\Delta^v$')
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
    pf.save(fig, OUT, 'dvhat_vs_wind')


def main():
    R = rows()
    os.makedirs(OUT, exist_ok=True)
    print(table(R))
    errors(R, 'helix', '6 m/s + gusts', 'errors_helix_gusts')
    errors(R, 'hover', '6 m/s + gusts', 'errors_hover_gusts')
    errors(R, 'helix', '9 m/s', 'errors_helix_9ms')
    helix3d(R)
    dvhat_vs_wind(R)
    for f in sorted(os.listdir(OUT)):
        print(os.path.join(OUT, f))


if __name__ == '__main__':
    main()
