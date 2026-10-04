#!/usr/bin/env python3
"""Table of S1 results (median [min, max] over repeats) from run_S1.py summaries.

usage: s1_table.py results/S1_tw35_scale1.00_summary.json [...] [--csv out.csv]
Columns: RMS |e_p| (t > 1 s), worst bound ratio (max over the 9 ratios, and which one), time in
actuator/allocator saturation, time with any saturation flag, |DU_hat_3| max and RMS, RMS of the
DU_hat_3 estimation error, EKF position error vs ground truth (RMS, constant offset at t = 0 removed: the
GPS/baro EKF origin differs from Gazebo's).
"""
import argparse
import csv
import json

import numpy as np

RATIO_NAMES = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']


def med_range(x, scale=1.0, fmt='{:.0f}'):
    x = np.asarray(x, float) * scale
    if not np.isfinite(x).any():
        return 'n/a'
    return f"{fmt.format(np.nanmedian(x))} [{fmt.format(np.nanmin(x))}, {fmt.format(np.nanmax(x))}]"


def rows_of(path):
    d = json.load(open(path))
    out = []
    for v in d['variants']:
        ms = [m for m in v['metrics'] if m.get('ok')]
        if not ms:
            continue
        ratios = np.array([m['r_ep'] + m['r_ev'] + m['r_eT'] for m in ms])
        worst = ratios.max(0)
        k = int(np.argmax(worst))
        extra = v.get('params') or {}
        label = v['label'] + (' ' + ' '.join(f'{a}={b}' for a, b in extra.items()) if extra else '')
        out.append(dict(
            scale=v['scale'], variant=v['variant'], label=label, n=len(ms),
            rms=[m['rms_ep'] for m in ms], rmax=[m['r_max'] for m in ms], worst_name=RATIO_NAMES[k],
            sat_act=[m['sat_act'] for m in ms], sat_any=[m['sat_any'] for m in ms], sat_u=[m['sat_u'] for m in ms],
            du3_max=[m['du3_max'] for m in ms], du3_rms=[m['du3_rms'] for m in ms],
            du3_err=[m['du3_err_rms'] for m in ms], du3_true=[m['du3_true_max'] for m in ms],
            est_rms=[m.get('est_rms_aligned', np.nan) for m in ms], est_max=[m.get('est_max_aligned', np.nan) for m in ms]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('summaries', nargs='+')
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    rows = [r for p in a.summaries for r in rows_of(p)]
    print('| scale | variant | RMS e_p [mm] | worst bound ratio (median, max, which) | sat. actuator [%] | sat. any [%] '
          '| DU_hat_3 max [rad/s^2] | DU_hat_3 RMS | RMS(DU_hat_3 - DU_3) | EKF-GT RMS [mm] (offset at t=0 removed) |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for r in rows:
        print(f"| {r['scale']:.1f} | {r['label']} | {med_range(r['rms'], 1e3)} | {np.median(r['rmax']):.2f}, {max(r['rmax']):.2f} ({r['worst_name']}) "
              f"| {med_range(r['sat_act'], 100)} | {med_range(r['sat_any'], 100)} | {med_range(r['du3_max'], 1, '{:.2f}')} "
              f"| {med_range(r['du3_rms'], 1, '{:.2f}')} | {med_range(r['du3_err'], 1, '{:.2f}')} | {med_range(r['est_rms'], 1e3, '{:.1f}')} |")
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['scale', 'variant', 'label', 'n', 'rms_ep_med_mm', 'rms_ep_min_mm', 'rms_ep_max_mm', 'rmax_med', 'rmax_max',
                        'worst_ratio', 'sat_act_med_pct', 'sat_any_med_pct', 'du3_max_med', 'du3_rms_med', 'du3_err_rms_med', 'est_rms_med_mm',
                        'est_max_max_mm'])
            for r in rows:
                w.writerow([r['scale'], r['variant'], r['label'], r['n'], np.median(r['rms']) * 1e3, min(r['rms']) * 1e3,
                            max(r['rms']) * 1e3, np.median(r['rmax']), max(r['rmax']), r['worst_name'],
                            np.median(r['sat_act']) * 100, np.median(r['sat_any']) * 100, np.nanmedian(r['du3_max']),
                            np.median(r['du3_rms']), np.nanmedian(r['du3_err']), np.nanmedian(r['est_rms']) * 1e3, np.nanmax(r['est_max']) * 1e3])


if __name__ == '__main__':
    main()
