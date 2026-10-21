#!/usr/bin/env python3
"""Figures and tables of Sec. V of the journal paper (journal/v2/OFQ_journal_v2.tex): final xi-law configuration
(airframe 4063 + sigma^b_z = sigma_z) against the PX4 cascades, from the final campaign runs.

Runs (one scenario per flight; medians over the runs of a cell):
  S1/S2    Proposed: S1_J2_scale{1.00,0.30}{,_b} (variant 11; no compensation: 01), 6 runs;
           PX4 (default), PX4 (tuned): S2_J_px4_{default,tuned}_scale{1.00,0.30}{,_b}, 6 runs
  S3       Proposed: S3J2 (base winds), S3J2gust (gust sweep), 3 runs; PX4: the PX4 rows of S3J, S3Jgust
  model    Proposed: MEJ2_<case>_S1_blf, MEJ2_<case>_S3 (6 runs); PX4: ME_<case>_S1_px4_*, ME_<case>_S3 (3 runs)

Metrics (blf_debug at 1 kHz, the same bounds for every controller: Table I, l^p = (0.2, 1.0, 1.1) m,
m^v = (1.0, 2.5, 1.4) m/s, l^Theta = (1.4, 1.4, 2.1) rad):
  rms      RMS ||e_p|| over t in (1, 6] s [mm]
  ep1      max |e^p_1| over [0, 6] s [m]
  r        max |e|/bound over [0, 6] s of e^p, e^v (EKF velocity), and for the proposed law also e^Theta and xi_hat
           (bound b); e^Theta of the PX4 cascades is the error to their own attitude setpoint and is not counted
  within   all ratios of r <= 1; lost: a ratio of e^p or e^v > 5
  sat      share of [0, 6] s with the thrust or a torque saturated (normalized setpoint clipped or allocator unable)

Style: plots.py / final_figures_v6 (Computer Modern, full box, dotted grid, line code of v6), figure widths of the
IEEE two-column page (3.5 in column, 7.16 in text), saved with a tight bounding box.

Outputs: results/journal_figures/sec5/{*.pdf, *.png, tables/*.tex, metrics.json}

usage: journal_figures.py [--no-cache]
"""
import argparse
import json
import os

import numpy as np

import final_figures_v6 as ff          # rcParams of plots.py (via postprocess), line code, TrueType fonts, box3d
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402
from diag_barrier_exit import scenario
from paths import ROOT
from ulog_tools import vec

OUT = os.path.join(ROOT, 'results', 'journal_figures', 'sec5')
LP = np.array([0.2, 1.0, 1.1])
MV = np.array([1.0, 2.5, 1.4])
LT = np.array([1.4, 1.4, 2.1])
B = np.array([0.99855, 2.24082, 0.92287])
COLW, TEXTW = 3.5, 7.16
DEC = ff.DEC
CTRLS = ['BLF paper', 'BLF COMP=0', 'PX4 default', 'PX4 tuned']
LABEL = dict(ff.LABEL)
STYLE = ff.STYLE
CASES = [('nominal', 'Nominal'), ('m080', r'$0.8\,m$'), ('m130', r'$1.3\,m$'), ('j080', r'$0.8\,J$'),
         ('j120', r'$1.2\,J$'), ('m130j120', r'$1.3\,m$, $1.2\,J$')]
SAT = ff.s1_metrics.SAT_ACT


def save(fig, name):
    os.makedirs(OUT, exist_ok=True)
    for ext, kw in (('pdf', {}), ('png', dict(dpi=200))):
        fig.savefig(os.path.join(OUT, f'{name}.{ext}'), bbox_inches='tight', pad_inches=0.015, **kw)
    plt.close(fig)


def res(name):
    return json.load(open(os.path.join(ROOT, 'results', name)))


def s1_runs(tag, variant='11'):
    return [m for v in res(f'{tag}_summary.json')['variants'] if v['variant'] == variant for m in v['metrics']]


def s3_rows(tag, ctrl, case, wind=None):
    return [r for r in res(f'{tag}_runs.json')['rows'] if r['controller'] == ctrl and r['case'] == case
            and (wind is None or r['wind'] == wind)]


def log_of(m):
    log = m['log'].split('@')[0]
    return log if os.path.isabs(log) else os.path.join(ROOT, log)


class Metrics:
    def __init__(self, use_cache=True):
        self.path = os.path.join(OUT, 'metrics.json')
        self.cache = json.load(open(self.path)) if use_cache and os.path.exists(self.path) else {}

    def __call__(self, m, blf):
        key = f"{m['log']}@{m.get('seg', 0)}"
        if key not in self.cache:
            S, _ = scenario(log_of(m), int(m.get('seg', 0)))
            t = S['t_scen'].astype(float)
            w = (t >= 0) & (t <= 6.0)
            j = (t > 1.0) & w
            ep, ev, eT, xi = (vec(S, k)[w].astype(float) for k in ('e_p', 'e_v', 'e_theta', 'xi_hat'))
            ok = bool(w.any() and t[w].max() >= 5.99 and np.all(np.isfinite(np.c_[ep, ev])))
            n = np.linalg.norm(vec(S, 'e_p')[j].astype(float), axis=1)
            r_pv = np.r_[np.abs(ep).max(0) / LP, np.abs(ev).max(0) / MV]
            r_bl = np.r_[np.abs(eT).max(0) / LT, np.abs(xi).max(0) / B]
            sf = S['sat_flags'][w].astype(np.int64)
            self.cache[key] = dict(ok=int(ok), rms=float(1e3 * np.sqrt(np.mean(n ** 2))), ep1=float(np.abs(ep[:, 0]).max()),
                                   r_pv=r_pv.tolist(), r_bl=r_bl.tolist(), sat=float(100 * np.mean((sf & SAT) != 0)))
        c = dict(self.cache[key])
        r = c['r_pv'] + (c['r_bl'] if blf else [])
        c.update(r=float(max(r)), within=int(max(r) <= 1.0), lost=int((not c['ok']) or max(c['r_pv']) > 5.0))
        return c

    def save(self):
        os.makedirs(OUT, exist_ok=True)
        json.dump(self.cache, open(self.path, 'w'))


def stats(M, runs, blf):
    ms = [M(m, blf) for m in runs]
    rms = np.array([x['rms'] for x in ms])
    return dict(n=len(ms), rms=rms, med=float(np.median(rms)), lo=float(rms.min()), hi=float(rms.max()),
                within=sum(x['within'] for x in ms), lost=sum(x['lost'] for x in ms),
                ep1=float(np.median([x['ep1'] for x in ms])), r=float(np.median([x['r'] for x in ms])),
                rmax=float(max(x['r'] for x in ms)), sat=float(np.median([x['sat'] for x in ms])))


def median_run(M, runs, blf):
    ms = [(M(m, blf), m) for m in runs]
    ms = [(x, m) for x, m in ms if x['ok'] and not x['lost']]
    k = int(np.argsort([x['rms'] for x, _ in ms])[len(ms) // 2])
    S, _ = scenario(log_of(ms[k][1]), int(ms[k][1].get('seg', 0)))
    t = S['t_scen']
    return {key: v[(t >= 0) & (t <= 8.0)] for key, v in S.items()}


def dec(b):
    return {k: v[::DEC] for k, v in b.items()}


# ------------------------------------------------------------------------------------------------------ figures

def fig_errors(runs, name, cols=('e_p', 'e_v', 'e_theta'), width=TEXTW, height=3.6, tmax=6.0):
    """3 x len(cols): errors of each axis with the design bounds; runs: [(ctrl, blf_debug)]"""
    lab = dict(e_p=(LP, r'e^p_%d\,[\mathrm{m}]'), e_v=(MV, r'e^v_%d\,[\mathrm{m/s}]'), e_theta=(LT, r'e^\Theta_%d\,[\mathrm{rad}]'))
    fig, ax = plt.subplots(3, len(cols), figsize=(width, height), sharex=True, squeeze=False)
    for j, f in enumerate(cols):
        Bd, fmt = lab[f]
        for i in range(3):
            a = ax[i, j]
            ymax = 0.0
            for c, b in runs:
                d = dec(b)
                E = vec(d, f)[:, i]
                a.plot(d['t_scen'], E, **STYLE[c], label=LABEL[c])
                ymax = max(ymax, np.max(np.abs(E[d['t_scen'] <= tmax])))
            a.axhline(Bd[i], **ff.RF, label='Bound')
            a.axhline(-Bd[i], **ff.RF)
            a.set_ylabel('$' + fmt % (i + 1) + '$', labelpad=1)
            a.set_xlim(0.0, tmax)
            yl = 1.12 * max(min(ymax, 1.6 * Bd[i]), Bd[i])
            a.set_ylim(-yl, yl)
            a.yaxis.set_major_locator(MaxNLocator(5, symmetric=True))
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=1)
    h, l = ax[0, 0].get_legend_handles_labels()
    nc = len(l) if len(cols) > 1 else 3
    fig.legend(h, l, loc='lower center', ncol=nc, fontsize=7, handlelength=2.4, bbox_to_anchor=(0.5, -0.01),
               columnspacing=1.0)
    fig.tight_layout(rect=(0, 0.035 if len(cols) > 1 else 0.11, 1, 1), h_pad=0.3, w_pad=0.6)
    save(fig, name)


def fig_ratio(M, runs_by_ctrl, name):
    """worst bound ratio of each S1 run (scale 1.0 and 0.3) for the four controllers"""
    fig, ax = plt.subplots(1, 1, figsize=(COLW, 2.0))
    xt = []
    for k, (lab, c, runs) in enumerate(runs_by_ctrl):
        r = [M(m, c.startswith('BLF'))['r'] for m in runs]
        x = k + np.linspace(-0.18, 0.18, len(r))
        ax.semilogy(x, r, ls='none', marker=ff.MARK[c], color=STYLE[c]['color'], mfc='w' if 'scale 0.3' in lab else STYLE[c]['color'], ms=4)
        xt.append(lab)
    ax.axhline(1.0, **ff.RF)
    ax.set_xticks(range(len(xt)))
    ax.set_xticklabels(xt, fontsize=6.5)
    ax.set_ylabel('worst bound ratio')
    save(fig, name)


def fig_helix3d(runs, name):
    n = len(runs)
    fig = plt.figure(figsize=(TEXTW, 2.15))
    data = []
    for c, b in runs:
        d = dec(b)
        w = d['t_scen'] <= 6.0
        pd, p = vec(d, 'p_d')[w], vec(d, 'p_meas')[w]
        p0 = pd[0].copy()
        data.append((c, pd - p0, p - p0))
    allp = np.vstack([np.vstack([pd, p]) for _, pd, p in data])
    lo, hi = allp.min(0), allp.max(0)
    handles = {}
    for k, (c, pd, p) in enumerate(data):
        a = fig.add_subplot(1, n, k + 1, projection='3d')
        hr, = a.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **ff.RF, label='Reference')
        hc, = a.plot(p[:, 0], p[:, 1], -p[:, 2], **STYLE[c], label=LABEL[c])
        handles.setdefault('Reference', hr)
        handles[LABEL[c]] = hc
        a.set_xlim3d(lo[0], hi[0])
        a.set_ylim3d(lo[1], hi[1])
        a.set_zlim3d(-hi[2], -lo[2])
        for ax_ in (a.xaxis, a.yaxis):
            ax_.set_major_locator(MaxNLocator(4))
        a.zaxis.set_major_locator(MaxNLocator(3))
        a.tick_params(labelsize=7, pad=0)
        ff.box3d(a)
        a.set_xlabel(r'$x\,[\mathrm{m}]$', fontsize=8, labelpad=-3)
        a.set_ylabel(r'$y\,[\mathrm{m}]$', fontsize=8, labelpad=-1)
        a.set_zlabel(r'$-z\,[\mathrm{m}]$', fontsize=8, labelpad=-3)
        a.set_title(LABEL[c], fontsize=8, pad=-6)
        a.set_box_aspect(None, zoom=0.92)
        a.patch.set_alpha(0.0)
    fig.legend(list(handles.values()), list(handles.keys()), loc='lower center', ncol=len(handles), fontsize=7,
               bbox_to_anchor=(0.5, 0.0))
    fig.subplots_adjust(left=0.0, right=0.98, bottom=0.12, top=0.95, wspace=0.08)
    save(fig, name)


def torque_sat_intervals(b, tmax=6.0, gap=0.02):
    """intervals where the torque setpoint is clipped or the allocator cannot produce it (bits 19-22 of sat_flags),
    merged across gaps shorter than gap [s]"""
    t, f = b['t_scen'], b['sat_flags'].astype(np.int64)
    on = (((f >> 19) & 0xF) > 0) & (t >= 0.0) & (t <= tmax)
    idx = np.where(on)[0]
    if not len(idx):
        return []
    segs = np.split(idx, np.where(np.diff(t[idx]) > gap)[0] + 1)
    return [(t[s[0]], t[s[-1]]) for s in segs]


def fig_disturbances(b, name):
    d = dec(b)
    t = d['t_scen']
    w = t <= 6.0
    sat = torque_sat_intervals(b)
    fig, ax = plt.subplots(3, 2, figsize=(TEXTW, 2.7), sharex=True)
    for j, (true, est, sym, unit) in enumerate([('dv_true', 'dv_hat', r'\Delta^v', r'\mathrm{m/s^2}'),
                                                 ('du_true', 'du_hat', r'\Delta^\Upsilon', r'\mathrm{rad/s^2}')]):
        for i in range(3):
            a = ax[i, j]
            for k, (t0, t1) in enumerate(sat):
                a.axvspan(t0, t1, color='0.85', lw=0, zorder=0, label='Torque saturated' if k == 0 else None)
            D, Dh = vec(d, true)[w, i], vec(d, est)[w, i]
            a.plot(t[w], D, **ff.RF, label='Injected')
            a.plot(t[w], Dh, **ff.ST, label='Estimate')
            a.set_ylabel(r'$%s_%d\,[%s]$' % (sym, i + 1, unit), labelpad=1)
            a.set_xlim(0.0, 6.0)
            lo, hi = min(D.min(), np.percentile(Dh, 0.5)), max(D.max(), np.percentile(Dh, 99.5))
            pad = 0.12 * (hi - lo) + 0.1
            a.set_ylim(lo - pad, hi + pad)
        ax[2, j].set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=1)
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=3, fontsize=7, handlelength=2.6, bbox_to_anchor=(0.5, -0.01))
    fig.tight_layout(rect=(0, 0.05, 1, 1), h_pad=0.3, w_pad=0.8)
    save(fig, name)
    on = sum(t1 - t0 for t0, t1 in sat)
    print(f'{name}: {len(sat)} torque-saturated intervals, {on:.2f} s of [0, 6] s')


def fig_rms_vs_gust(M, name):
    winds = [('6 m/s + gusts +-3', 3.0), ('6 m/s + gusts +-6', 6.0), ('6 m/s + gusts +-9', 9.0)]
    fig, ax = plt.subplots(2, 1, figsize=(COLW, 3.05), sharex=True)
    for j, case in enumerate(['hover', 'helix']):
        a = ax[j]
        for k, c in enumerate(CTRLS):
            tag = 'S3J2gust' if c.startswith('BLF') else 'S3Jgust'
            st, dx = STYLE[c], (k - 1.5) * 0.12
            S = [stats(M, s3_rows(tag, c, case, w), c.startswith('BLF')) for w, _ in winds]
            A = np.array([g for _, g in winds])
            med = np.array([s['med'] for s in S])
            lo, hi = np.array([s['lo'] for s in S]), np.array([s['hi'] for s in S])
            a.errorbar(A + dx, med, yerr=[med - lo, hi - med], color=st['color'], ls=st['ls'], lw=st['lw'],
                       marker=ff.MARK[c], ms=3.5, capsize=2, label=LABEL[c])
            s9 = stats(M, s3_rows(tag, c, case, '9 m/s + gusts +-6'), c.startswith('BLF'))
            a.errorbar(6.0 + dx, s9['med'], yerr=[[s9['med'] - s9['lo']], [s9['hi'] - s9['med']]], color=st['color'],
                       marker=ff.MARK[c], mfc='w', ms=4.5, capsize=2, ls='none')
        a.set_yscale('log')
        a.set_ylim(*((6, 700) if case == 'hover' else (40, 700)))
        y0, y1 = a.get_ylim()
        tk = [v for v in (5, 10, 20, 50, 100, 200, 500, 1000) if y0 <= v <= y1]
        a.set_yticks(tk)
        a.set_yticklabels([f'${v}$' for v in tk])
        a.yaxis.set_minor_formatter(plt.NullFormatter())
        a.grid(True, which='major', ls=':', alpha=0.6)
        a.set_xticks([3, 6, 9])
        a.set_xticklabels([r'$\pm 3$', r'$\pm 6$', r'$\pm 9$'])
        a.set_xlim(1.8, 10.2)
        a.set_ylabel(r'RMS $\|e^p\|\,[\mathrm{mm}]$', labelpad=1)
        a.text(0.02, 0.96, f'({"ab"[j]}) {case}', transform=a.transAxes, ha='left', va='top', fontsize=8)
    h, l = ax[0].get_legend_handles_labels()
    h.append(plt.Line2D([], [], color='k', marker='o', mfc='w', ls='none', ms=4.5))
    l.append(r'wind 9 m/s, gusts $\pm 6$ m/s')
    ax[1].set_xlabel(r'gust amplitude $[\mathrm{m/s}]$', labelpad=1)
    fig.legend(h, l, loc='lower center', ncol=2, fontsize=7, handlelength=2.6, bbox_to_anchor=(0.5, -0.01),
               columnspacing=0.8, handletextpad=0.5, labelspacing=0.25, borderpad=0.3)
    fig.subplots_adjust(left=0.17, right=0.98, top=0.99, bottom=0.255, hspace=0.07)
    save(fig, name)


def fig_misalignment(name):
    """||(R_d - R) e_z|| over [0, 0.5] s: S1 nominal (scale 1.0) and the lost runs with mass x0.8"""
    import csv
    rows = list(csv.DictReader(open(os.path.join(ROOT, 'results', 'journal_checks', 'euler_runs.csv'))))
    fig, a = plt.subplots(1, 1, figsize=(COLW, 1.9))
    seen = set()
    for r in rows:
        nominal = r['scenario'] == 'S1 scale 1.0' and r['controller'] == 'BLF paper'
        lost = r['scenario'] == 'm080, S1 scale 1.0' and r['controller'] == 'BLF paper' and r['lost'] == '1'
        if not (nominal or lost):
            continue
        S, _ = scenario(os.path.join(ROOT, r['log'].split('@')[0]), 0)
        t = S['t_scen'].astype(float)
        i = (t >= 0) & (t <= 0.5)
        u, th = vec(S, 'u')[i].astype(float), vec(S, 'theta')[i].astype(float)
        rd3 = -u / np.linalg.norm(u, axis=1)[:, None]
        ph, tt, ps = th[:, 0], th[:, 1], th[:, 2]
        r3 = np.column_stack([np.cos(ph) * np.sin(tt) * np.cos(ps) + np.sin(ph) * np.sin(ps),
                              np.cos(ph) * np.sin(tt) * np.sin(ps) - np.sin(ph) * np.cos(ps), np.cos(ph) * np.cos(tt)])
        lab = 'Nominal vehicle' if nominal else r'Mass $\times0.8$, lost'
        st = ff.ST if nominal else dict(color='r', ls='-', lw=0.9)
        a.plot(t[i], np.linalg.norm(rd3 - r3, axis=1), **st, label=None if lab in seen else lab)
        seen.add(lab)
    a.set_xlim(0, 0.5)
    a.set_ylim(0, 1.5)
    a.set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=1)
    a.set_ylabel(r'$\|(R_d-R)e_z\|$', labelpad=1)
    a.legend(fontsize=7, loc='upper right')
    save(fig, name)


# ------------------------------------------------------------------------------------------------------ tables

def cell(s, bold_out=True):
    v = f"{s['med']:.0f}"
    if s['lost']:
        v += r'$^\dagger$'
    elif bold_out and s['within'] < s['n']:
        v += r'$^\ast$'
    return v


def table_s1(M):
    src = {sc: {'BLF paper': (s1_runs(f'S1_J2_scale{sc}') + s1_runs(f'S1_J2_scale{sc}_b'), True),
                'BLF COMP=0': (s1_runs(f'S1_J2_scale{sc}', '01') + s1_runs(f'S1_J2_scale{sc}_b', '01'), True),
                'PX4 default': (s1_runs(f'S2_J_px4_default_scale{sc}') + s1_runs(f'S2_J_px4_default_scale{sc}_b'), False),
                'PX4 tuned': (s1_runs(f'S2_J_px4_tuned_scale{sc}') + s1_runs(f'S2_J_px4_tuned_scale{sc}_b'), False)}
           for sc in ('1.00', '0.30')}
    ST = {sc: {c: stats(M, *src[sc][c]) for c in CTRLS} for sc in src}
    L = ['% Generated by scripts/journal_figures.py: S1 (proposed) and S2 (PX4 cascades), 6 runs per cell, medians.',
         r'\begin{tabular}{lcccc}', r'\hline',
         r'& Proposed & Proposed, & PX4 & PX4 \\', r'& & no comp. & (default) & (tuned) \\', r'\hline']
    for sc, title in (('1.00', 'Disturbance scale $s=1$'), ('0.30', 'Disturbance scale $s=0.3$')):
        S = ST[sc]
        L += [r'\multicolumn{5}{l}{\emph{%s}} \\' % title,
              'RMS $\\|e^p\\|$ [mm] & ' + ' & '.join(f"{S[c]['med']:.0f}" for c in CTRLS) + r' \\',
              '\\quad range & ' + ' & '.join(f"{S[c]['lo']:.0f}--{S[c]['hi']:.0f}" for c in CTRLS) + r' \\',
              '$\\max|e^p_1|$ [m] & ' + ' & '.join(f"{S[c]['ep1']:.3f}" for c in CTRLS) + r' \\',
              'Worst bound ratio & ' + ' & '.join((r'\textbf{%.2f}' if S[c]['r'] > 1 else '%.2f') % S[c]['r'] for c in CTRLS) + r' \\',
              'Runs within bounds & ' + ' & '.join(f"{S[c]['within']}/{S[c]['n']}" for c in CTRLS) + r' \\',
              'Actuator sat. [\\%] & ' + ' & '.join(f"{S[c]['sat']:.0f}" for c in CTRLS) + r' \\', r'\hline']
    L += [r'\end{tabular}']
    write('table_S1.tex', L)
    return ST


def table_s3(M):
    rows = [('hover', '3 m/s', 'S3J', '3'), ('hover', '6 m/s', 'S3J', '6'), ('hover', '9 m/s', 'S3J', '9'),
            ('hover', '6 m/s + gusts +-3', 'S3Jgust', r'6, $\pm3$'), ('hover', '6 m/s + gusts +-6', 'S3Jgust', r'6, $\pm6$'),
            ('hover', '6 m/s + gusts +-9', 'S3Jgust', r'6, $\pm9$'), ('hover', '9 m/s + gusts +-6', 'S3Jgust', r'9, $\pm6$'),
            ('helix', '3 m/s', 'S3J', '3'), ('helix', '6 m/s', 'S3J', '6'), ('helix', '9 m/s', 'S3J', '9'),
            ('helix', '6 m/s + gusts +-3', 'S3Jgust', r'6, $\pm3$'), ('helix', '6 m/s + gusts +-6', 'S3Jgust', r'6, $\pm6$'),
            ('helix', '6 m/s + gusts +-9', 'S3Jgust', r'6, $\pm9$'), ('helix', '9 m/s + gusts +-6', 'S3Jgust', r'9, $\pm6$')]
    L = ['% Generated by scripts/journal_figures.py: S3, RMS ||e_p|| [mm], medians of 3 runs; * some run out of bounds.',
         r'\begin{tabular}{lcccc}', r'\hline',
         r'Wind [m/s] & Proposed & Proposed, & PX4 & PX4 \\', r'(mean, gusts) & & no comp. & (default) & (tuned) \\', r'\hline']
    out = {}
    for case in ('hover', 'helix'):
        L.append(r'\multicolumn{5}{l}{\emph{%s}} \\' % ('Hover' if case == 'hover' else 'Helix'))
        for cs, w, tag, lab in rows:
            if cs != case:
                continue
            cells = []
            for c in CTRLS:
                t = tag.replace('S3J', 'S3J2') if c.startswith('BLF') else tag
                s = stats(M, s3_rows(t, c, case, w), c.startswith('BLF'))
                out[(case, w, c)] = s
                cells.append(cell(s))
            L.append(f'{lab} & ' + ' & '.join(cells) + r' \\')
        L.append(r'\hline')
    L += [r'\end{tabular}']
    write('table_S3.tex', L)
    return out


def table_model(M):
    L = ['% Generated by scripts/journal_figures.py: model error, RMS ||e_p|| [mm], medians (proposed 6 runs, PX4 3 runs);',
         '% dagger: some run lost (ratio > 5), *: some run out of bounds.',
         r'\begin{tabular}{lcccccc}', r'\hline',
         r'& \multicolumn{3}{c}{S1, $s=1$} & \multicolumn{3}{c}{Helix, 6 m/s, gusts $\pm9$ m/s} \\',
         r'Vehicle & Prop. & PX4 (d) & PX4 (t) & Prop. & PX4 (d) & PX4 (t) \\', r'\hline']
    out = {}
    for case, lab in CASES:
        cells = []
        for scen in ('S1', 'helix'):
            for c in ('BLF paper', 'PX4 default', 'PX4 tuned'):
                if scen == 'S1':
                    runs = s1_runs(f'MEJ2_{case}_S1_blf') if c == 'BLF paper' else \
                        s1_runs(f"ME_{case}_S1_px4_{c.split()[1]}")
                else:
                    runs = s3_rows(f'MEJ2_{case}_S3' if c == 'BLF paper' else f'ME_{case}_S3', c, 'helix')
                s = stats(M, runs, c == 'BLF paper')
                out[(case, scen, c)] = s
                cells.append(cell(s))
        L.append(f'{lab} & ' + ' & '.join(cells) + r' \\')
    L += [r'\hline', r'\end{tabular}']
    write('table_model.tex', L)
    # no compensation and hover (text only)
    for case, _ in CASES:
        for scen, case_s3 in (('S1', None), ('hover', 'hover'), ('helix', 'helix')):
            runs = s1_runs(f'MEJ2_{case}_S1_blf', '01') if scen == 'S1' else s3_rows(f'MEJ2_{case}_S3', 'BLF COMP=0', case_s3)
            out[(case, scen, 'BLF COMP=0')] = stats(M, runs, True)
            if scen == 'hover':
                for c in ('BLF paper', 'PX4 default', 'PX4 tuned'):
                    runs = s3_rows(f'MEJ2_{case}_S3' if c == 'BLF paper' else f'ME_{case}_S3', c, 'hover')
                    out[(case, 'hover', c)] = stats(M, runs, c == 'BLF paper')
    return out


def write(name, lines):
    os.makedirs(os.path.join(OUT, 'tables'), exist_ok=True)
    open(os.path.join(OUT, 'tables', name), 'w').write('\n'.join(lines) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-cache', action='store_true')
    a = ap.parse_args()
    M = Metrics(not a.no_cache)
    S1 = table_s1(M)
    S3 = table_s3(M)
    ME = table_model(M)
    M.save()
    summary = dict(S1={sc: {c: {k: v for k, v in s.items() if k != 'rms'} for c, s in d.items()} for sc, d in S1.items()},
                   S3={' | '.join(k): {kk: vv for kk, vv in s.items() if kk != 'rms'} for k, s in S3.items()},
                   model={' | '.join(k): {kk: vv for kk, vv in s.items() if kk != 'rms'} for k, s in ME.items()})
    json.dump(summary, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)

    # figures: median runs of S1 at scale 1.0
    med = {c: median_run(M, src, c.startswith('BLF')) for c, src in
           [('BLF paper', s1_runs('S1_J2_scale1.00') + s1_runs('S1_J2_scale1.00_b')),
            ('PX4 default', s1_runs('S2_J_px4_default_scale1.00') + s1_runs('S2_J_px4_default_scale1.00_b')),
            ('PX4 tuned', s1_runs('S2_J_px4_tuned_scale1.00') + s1_runs('S2_J_px4_tuned_scale1.00_b'))]}
    S1C = ['BLF paper', 'PX4 default', 'PX4 tuned']
    fig_errors([(c, med[c]) for c in S1C], 'S1_errors')
    fig_helix3d([(c, med[c]) for c in S1C], 'S1_helix3d')
    fig_disturbances(med['BLF paper'], 'S1_disturbances')
    fig_rms_vs_gust(M, 'S3_rms_vs_gust')
    s3 = {c: median_run(M, s3_rows('S3J2gust' if c.startswith('BLF') else 'S3Jgust', c, 'helix', '6 m/s + gusts +-9'),
                        c.startswith('BLF')) for c in CTRLS}
    fig_errors([(c, s3[c]) for c in CTRLS], 'S3_helix_gusts_ep', cols=('e_p',), width=COLW, height=2.9)
    fig_misalignment('misalignment')
    for f in sorted(os.listdir(OUT)):
        if f.endswith('.pdf'):
            print(os.path.join(OUT, f))


if __name__ == '__main__':
    main()
