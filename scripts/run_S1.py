#!/usr/bin/env python3
"""Scenario S1 (spec Sec. 7): four variants (BLF_COMP x BLF_OF) at one disturbance scale, with repeats,
in parallel SITL instances; figures of the median run of every variant and metrics (median and range).

usage: run_S1.py --gains results/final_gains.json --scale 1.0 [--reps 3] [--variants 11,01,10,00]
                 [--extra-variant 116:label]   (non-spec diagnostic variants: COMP OF MASK)
                 [--batch 1] [--seed-base N]   (one scenario per flight; Gazebo/gz_bridge random seeds N + i)
"""
import argparse
import csv
import glob
import json
import os
import shutil
import time

import numpy as np

from paths import ROOT
import blf_flight as bf
import sitl_tune as st
import s1_metrics

LABELS = {'11': 'COMP=1, OF=1 (paper)', '01': 'COMP=0, OF=1', '10': 'COMP=1, OF=0', '00': 'COMP=0, OF=0'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gains', required=True)
    ap.add_argument('--scale', type=float, required=True)
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--variants', default='11,01,10,00')
    ap.add_argument('--extra-variant', action='append', default=[], help='COMP OF MASK[:label]')
    ap.add_argument('--speed', type=float, default=3.0)
    ap.add_argument('--instances', type=int, default=4)
    ap.add_argument('--batch', type=int, default=3)
    ap.add_argument('--tag', default='')
    ap.add_argument('--label', default='', help='label of the (single) variant, e.g. PX4 factory tuning (S2)')
    ap.add_argument('--param', action='append', default=[], help='fixed NAME=VALUE for all flights (e.g. BLF_EXACT_MAP=0)')
    ap.add_argument('--seed-base', type=int, default=None, help='simulation seed of the flight of item i: seed_base + i')
    a = ap.parse_args()
    tag = a.tag or f'S1_scale{a.scale:.2f}'
    g = st.load_gains(a.gains)
    variants = []
    for v in a.variants.split(','):
        variants.append((v, dict(g, comp=int(v[0]), of=int(v[1]), comp_mask=15), a.label or LABELS.get(v, v)))
    for ev in a.extra_variant:
        code, _, label = ev.partition(':')
        variants.append((code, dict(g, comp=int(code[0]), of=int(code[1]), comp_mask=int(code[2:])),
                         label or f'COMP={code[0]}, OF={code[1]}, mask {code[2:]}'))
    items, keys = [], []
    for vi, (code, gv, label) in enumerate(variants):
        for r in range(a.reps):
            items.append((gv, a.scale))
            keys.append(vi)
    a.tag = tag
    t0 = time.time()
    extra = {k: bf.parse_value(v) for k, v in (kv.split('=') for kv in a.param)}
    res = st.evaluate(items, a, g, tag, extra)
    # keep the segment logs: evaluate() stores one ULog per flight under logs/tuning/<tag>_*.ulg
    runs_dir = os.path.join(ROOT, 'logs', 'S1', tag)
    os.makedirs(runs_dir, exist_ok=True)
    summary = []
    for vi, (code, gv, label) in enumerate(variants):
        ms = [m for k, m in zip(keys, res) if k == vi]
        rms = np.array([m.get('rms_ep', np.nan) for m in ms])
        ok = [m.get('ok', 0) for m in ms]
        rmax = np.array([m.get('r_max', np.nan) for m in ms])
        summary.append(dict(variant=code, label=label, scale=a.scale, reps=len(ms), ok=ok,
                            rms_ep_median=float(np.nanmedian(rms)), rms_ep_min=float(np.nanmin(rms)),
                            rms_ep_max=float(np.nanmax(rms)), r_max_median=float(np.nanmedian(rmax)),
                            r_max_max=float(np.nanmax(rmax)),
                            sat_act_median=float(np.nanmedian([m.get('sat_act', np.nan) for m in ms])),
                            du3_max_median=float(np.nanmedian([m.get('du3_max', np.nan) for m in ms])),
                            est_rms_median=float(np.nanmedian([m.get('est_rms', np.nan) for m in ms])),
                            params=extra,
                            sat_any_median=float(np.nanmedian([m.get('sat_any', np.nan) for m in ms])),
                            metrics=ms))
        print(f'{label:32s} scale {a.scale:.2f}: RMS |e_p| median {np.nanmedian(rms)*1e3:.0f} mm '
              f'[{np.nanmin(rms)*1e3:.0f}, {np.nanmax(rms)*1e3:.0f}], max bound ratio median {np.nanmedian(rmax):.2f} '
              f'(worst {np.nanmax(rmax):.2f}), ok {ok}', flush=True)
    with open(os.path.join(ROOT, 'results', f'{tag}_summary.json'), 'w') as f:
        json.dump(dict(tag=tag, gains=g, variants=summary, wall_time_s=time.time() - t0), f, indent=1)
    # copy this tag's flight logs
    for f in glob.glob(os.path.join(ROOT, 'logs', 'tuning', f'{tag}_*.ulg')):
        shutil.copy2(f, runs_dir)
    print('logs in', runs_dir)


if __name__ == '__main__':
    main()
