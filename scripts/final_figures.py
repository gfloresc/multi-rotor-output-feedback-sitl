#!/usr/bin/env python3
"""Paper figures of the base configuration with the chosen l_p1 (the previous figures are kept):

  <out>/errors_scale{0.30,1.00}, helix3d, disturbances_BLF_scale1.00, thrust_torque_scale1.00   (S1/S2, as paper_figures.py)
  <out>/S3/errors_hover_gusts, errors_helix_gusts, errors_helix_9ms, helix3d_wind, dvhat_vs_wind  (S3, as s3_report.py)

Bounds drawn: the base bounds (l_p1 of the base configuration, the other bounds of the paper); in the e_p1 panels the
paper's l_p1 = 0.097 m is drawn as a dotted reference. Runs: results/S1_base_scale*, S2_base_px4_tuned_scale*,
S3base_runs.json (median runs, as before).

usage: final_figures.py --lp1 0.15 [--out results/paper_figures/final]
"""
import argparse
import os

import numpy as np

import paper_figures as pf
import s3_report as s3
from paths import ROOT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lp1', type=float, required=True)
    ap.add_argument('--suffix', default='', help='campaign tag suffix (S1_base<suffix>_*, S2_base<suffix>_*, S3base<suffix>)')
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'paper_figures', 'final'))
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'S3'), exist_ok=True)
    pf.LP = np.array([a.lp1, 1.746, 1.746])
    pf.LP_REF = 0.097
    pf.SUMMARY = {('BLF', 's'): f'results/S1_base{a.suffix}_scale' + '{s}_summary.json', ('BLF_C0', 's'): f'results/S1_base{a.suffix}_scale' + '{s}_summary.json',
                  ('PX4F', 's'): 'results/S2_px4_factory_scale{s}_summary.json', ('PX4T', 's'): f'results/S2_base{a.suffix}_px4_tuned_scale' + '{s}_summary.json'}
    for s in ['0.30', '1.00']:
        pf.errors(s, a.out)
    pf.helix3d(a.out)
    pf.disturbances(a.out)
    pf.thrust_torque(a.out)
    s3.RUNS = os.path.join(ROOT, 'results', f'S3base{a.suffix}_runs.json')
    s3.OUT = os.path.join(a.out, 'S3')
    R = s3.rows()
    s3.errors(R, 'helix', '6 m/s + gusts', 'errors_helix_gusts')
    s3.errors(R, 'hover', '6 m/s + gusts', 'errors_hover_gusts')
    s3.errors(R, 'helix', '9 m/s', 'errors_helix_9ms')
    s3.helix3d(R)
    s3.dvhat_vs_wind(R)
    for d in (a.out, s3.OUT):
        for f in sorted(os.listdir(d)):
            if f.endswith(('.pdf', '.png')):
                print(os.path.join(d, f))


if __name__ == '__main__':
    main()
