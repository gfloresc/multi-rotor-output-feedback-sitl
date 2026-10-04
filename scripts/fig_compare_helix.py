#!/usr/bin/env python3
"""3D helix of S1: reference and the median run of several controllers in the same axes (S1 vs S2).

Style of postprocess.py (reference blue dash-dot). The median run of every summary (RMS |e_p|) is shown;
the EKF position is plotted (the measurement of both controllers), relative to the reference at t = 0 (every
scenario starts at its own hover point).

usage: fig_compare_helix.py --out results/figures --name S1_S2_scale1.00_helix3d \
           --run "BLF (paper)=results/S1_..._summary.json:11" --run "PX4 factory=results/S2_..._summary.json:11" ...
"""
import argparse
import json
import os

import numpy as np

import postprocess as pp   # style, scenario(), save()
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from ulog_tools import vec

STYLES = [dict(color='k', ls='-', lw=1.2), dict(color='tab:orange', ls='--', lw=1.2), dict(color='tab:green', ls='-', lw=1.0),
          dict(color='tab:purple', ls=':', lw=1.4), dict(color='tab:red', ls='-.', lw=1.0)]


def median_run(summary, variant):
    S = json.load(open(summary if os.path.isabs(summary) else os.path.join(ROOT, summary)))
    v = [x for x in S['variants'] if x['variant'] == variant][0]
    ms = [m for m in v['metrics'] if m.get('ok') and 'log' in m]
    rms = np.array([m['rms_ep'] for m in ms])
    m = ms[int(np.argsort(rms)[len(rms) // 2])]
    path = m['log'].split('@')[0]
    return (path if os.path.isabs(path) else os.path.join(ROOT, path)), m['seg'], m['rms_ep']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', action='append', required=True, help='LABEL=summary.json:VARIANT')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'figures'))
    ap.add_argument('--name', required=True)
    ap.add_argument('--title', default='')
    a = ap.parse_args()
    fig = plt.figure(figsize=(6.4, 5.2))
    ax = fig.add_subplot(1, 1, 1, projection='3d')
    ref_drawn = False
    for k, spec in enumerate(a.run):
        label, rest = spec.rsplit('=', 1)
        summary, variant = rest.rsplit(':', 1)
        path, seg, rms = median_run(summary, variant)
        b, _ = pp.scenario(path, seg=seg)
        pd, p = vec(b, 'p_d'), vec(b, 'p_meas')
        # every scenario starts at its own hover point: positions relative to the reference at t = 0
        pd0 = pd[0].copy()
        pd, p = pd - pd0, p - pd0
        if not ref_drawn:
            ax.plot(pd[:, 0], pd[:, 1], -pd[:, 2], **pp.RF, label=r'$p^d$')
            ref_drawn = True
        ax.plot(p[:, 0], p[:, 1], -p[:, 2], **STYLES[k % len(STYLES)], label=f'{label} (RMS {rms * 1e3:.0f} mm)')
    ax.set_xlabel(r'$x - x^d(0)\,[\mathrm{m}]$')
    ax.set_ylabel(r'$y - y^d(0)\,[\mathrm{m}]$')
    ax.set_zlabel(r'$-(z - z^d(0))\,[\mathrm{m}]$')
    if a.title:
        ax.set_title(a.title, fontsize=9)
    ax.legend(fontsize=7, loc='upper left')
    fig.tight_layout()
    pp.save(fig, a.out, a.name)
    print('written', os.path.join(a.out, a.name + '.pdf'))


if __name__ == '__main__':
    main()
