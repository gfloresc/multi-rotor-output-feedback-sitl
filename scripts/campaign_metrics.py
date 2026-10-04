#!/usr/bin/env python3
"""Per-run metrics of one scenario segment (blf_debug, 1 kHz) with explicit bounds, so that controllers and bound values
are compared with the same bounds:

  rms_ep       RMS |e_p| over t in (1, 6] s [m] (as s1_metrics)
  r            bound ratios max|e|/bound over t in [0, 6] s of e_p1..3, e_v1..3, e_Theta1..3 (bounds `lp` for the
               position, paper bounds for velocity and attitude)
  worst        largest of r and its state
  lost         loss of control: bound ratio > 5 with respect to the PAPER bounds (fixed physical thresholds, the same
               for every l_p1 value: |e_p1| > 0.485 m, ...) in [0, 6] s or over the whole scenario segment (helix,
               braking and hold), or incomplete/non-finite data
  sat_act      share of t in [0, 6] s with actuator/allocator saturation (normalized thrust/torque clipped or the
               allocator unable to produce the setpoint: sat_flags bits 18-23)
  sat_tq       idem, torque only (bits 19-22)
  max_ep1      max |e_p1| over t in [0, 6] s [m]
  pitch_err    max |theta - theta_f| over t in [0, 6] s [deg]
"""
import os

import numpy as np

from diag_barrier_exit import scenario
from paths import ROOT
from ulog_tools import vec

PAPER_LP = np.array([0.097, 1.746, 1.746])
PAPER_MV = np.array([0.485, 1.455, 1.164])
PAPER_LT = np.array([1.4, 1.4, 2.1])
STATES = ['e_p1', 'e_p2', 'e_p3', 'e_v1', 'e_v2', 'e_v3', 'e_T1', 'e_T2', 'e_T3']
SAT_ACT = (1 << 18) | (7 << 19) | (1 << 22) | (1 << 23)
SAT_TQ = (7 << 19) | (1 << 22)
LOST = 5.0


def log_seg(m):
    """(absolute log path, segment) of a metrics/rows entry ('log' may carry '@seg')."""
    log, _, seg = m['log'].partition('@')
    return (log if os.path.isabs(log) else os.path.join(ROOT, log)), int(seg or m.get('seg', 0))


def run_metrics(log, seg=0, lp=None, T1=6.0):
    S, P = scenario(log, seg)
    lp = np.array(lp if lp is not None else [P.get('BLF_LP_X', 0.097), P.get('BLF_LP_Y', 1.746), P.get('BLF_LP_Z', 1.746)], float)
    t = S['t_scen'].astype(float)
    w = (t >= 0) & (t <= T1)
    j = (t > 1.0) & (t <= T1)
    ws = t >= 0
    E = np.column_stack([vec(S, 'e_p'), vec(S, 'e_v'), vec(S, 'e_theta')]).astype(float)
    B = np.r_[lp, PAPER_MV, PAPER_LT]
    Bp = np.r_[PAPER_LP, PAPER_MV, PAPER_LT]
    ok = bool(w.any() and t[w].max() >= T1 - 0.01 and np.all(np.isfinite(E[w])))
    if not w.any():
        return dict(ok=0, lost=1)
    r = np.abs(E[w]).max(0) / B
    r_paper_seg = np.nanmax(np.abs(E[ws]) / Bp) if ws.any() else np.inf
    sf = S['sat_flags'][w].astype(np.int64)
    n = np.linalg.norm(E[j, :3], axis=1)
    k = int(np.argmax(r))
    return dict(ok=int(ok), rms_ep=float(np.sqrt(np.mean(n ** 2))) if j.any() else np.nan, r=[float(x) for x in r],
                worst=float(r[k]), worst_state=STATES[k],
                lost=int((not ok) or float(np.max(np.abs(E[w]).max(0) / Bp)) > LOST or r_paper_seg > LOST),
                sat_act=float(np.mean((sf & SAT_ACT) != 0)), sat_tq=float(np.mean((sf & SAT_TQ) != 0)),
                max_ep1=float(np.abs(E[w, 0]).max()), pitch_err=float(np.degrees(np.abs(S['theta[1]'][w] - S['theta_f[1]'][w]).max())),
                mean_ep=[float(x) for x in E[j, :3].mean(0)] if j.any() else [np.nan] * 3, lp1=float(lp[0]),
                lp1_log=float(P.get('BLF_LP_X', 0.097)), log=os.path.relpath(log, ROOT), seg=seg)


def summarize(ms):
    """median/min/max summary of a list of run_metrics dicts (runs with ok=0 count as lost and are excluded from the
    statistics)."""
    ok = [m for m in ms if m.get('ok')]
    out = dict(n=len(ms), lost=int(sum(m.get('lost', 1) for m in ms)))
    if not ok:
        return out
    arr = lambda key: np.array([m[key] for m in ok], float)
    R = np.array([m['r'] for m in ok])
    out.update(rms=arr('rms_ep') * 1e3, worst=arr('worst'), worst_state=STATES[int(np.argmax(R.max(0)))], per_state=R.max(0),
               sat_act=arr('sat_act') * 100, sat_tq=arr('sat_tq') * 100, max_ep1=arr('max_ep1'), pitch=arr('pitch_err'))
    return out


def fmt_med(x, f='{:.0f}'):
    return f'{f.format(np.median(x))} [{f.format(np.min(x))}, {f.format(np.max(x))}]'


def fmt_ratio(x):
    fr = lambda v: f'{v:.2f}' if v < 10 else f'{v:.0f}'
    return f'{fr(np.median(x))} ({fr(np.max(x))})'
