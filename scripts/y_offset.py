#!/usr/bin/env python3
"""y-offset diagnostics of S1 runs (run_S1.py summaries): mean e_p2 (t > 1 s), error of Dv_hat_2 with
respect to the injected Dv_2 (mean, RMS, mean while the actuator/allocator saturates and while not) and its
correlation with the saturation indicator and with the unallocated torque/thrust magnitudes.

usage: y_offset.py results/S1_tw35_oa_scale1.00_summary.json [...] [--variants 11,01] [--csv out.csv]
"""
import argparse
import csv
import json
import os

import numpy as np

from paths import ROOT
from ulog_tools import load, vec
import s1_metrics


def segment(b, k):
    ts = b['t_scen']
    st = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    return st[k], (st[k + 1] if k + 1 < len(st) else len(ts))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('summaries', nargs='+')
    ap.add_argument('--variants', default='11,01')
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    rows = []
    for path in a.summaries:
        S = json.load(open(path))
        for v in S['variants']:
            if v['variant'] not in a.variants.split(','):
                continue
            for m in v['metrics']:
                if not m.get('ok') or m.get('r_max', 1e9) > 50:     # lost control: not a steady offset
                    continue
                b = load(os.path.join(ROOT, m['log']), ['blf_debug'])['blf_debug']
                i0, i1 = segment(b, m['seg'])
                t = b['t_scen'][i0:i1]
                w, j = (t >= 0) & (t <= 6), (t > 1) & (t <= 6)
                err = (b['dv_hat[1]'] - b['dv_true[1]'])[i0:i1]
                sat = ((b['sat_flags'][i0:i1].astype(np.int64) & s1_metrics.SAT_ACT) != 0).astype(float)
                dtau = np.linalg.norm(vec(b, 'tau')[i0:i1] - vec(b, 'tau_applied')[i0:i1], axis=1)
                dT = np.abs(b['thrust'][i0:i1] - b['thrust_applied'][i0:i1])
                r = dict(tag=S['tag'], variant=v['variant'], seg=m['seg'], mean_ep2_mm=float(b['e_p[1]'][i0:i1][j].mean() * 1e3),
                         err_mean=float(err[w].mean()), err_rms=float(np.sqrt(np.mean(err[w] ** 2))),
                         err_mean_sat=float(err[w][sat[w] > 0].mean()) if sat[w].any() else float('nan'),
                         err_mean_unsat=float(err[w][sat[w] == 0].mean()), sat_pct=float(sat[w].mean() * 100),
                         corr_sat=float(np.corrcoef(sat[w], err[w])[0, 1]), corr_dtau=float(np.corrcoef(dtau[w], err[w])[0, 1]),
                         corr_dT=float(np.corrcoef(dT[w], err[w])[0, 1]))
                rows.append(r)
                print(f"{r['tag']:26s} {r['variant']} seg{r['seg']}: mean e_p2 {r['mean_ep2_mm']:6.0f} mm | Dv_hat_2 error mean "
                      f"{r['err_mean']:6.3f} RMS {r['err_rms']:5.2f} m/s^2 (saturated {r['err_mean_sat']:6.3f}, not {r['err_mean_unsat']:6.3f}) | "
                      f"corr with saturation {r['corr_sat']:5.2f}, |dtau| {r['corr_dtau']:5.2f}, |dT| {r['corr_dT']:5.2f} | sat {r['sat_pct']:3.0f} %")
    if a.csv and rows:
        with open(a.csv, 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            wr.writeheader()
            wr.writerows(rows)


if __name__ == '__main__':
    main()
