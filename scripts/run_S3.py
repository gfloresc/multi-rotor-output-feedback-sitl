#!/usr/bin/env python3
"""Scenario S3: robustness to wind (physical wind model of the BlfWrenchSystem plugin, BLF_WIND_*), same gains as
S1/S2. Controllers: BLF paper (airframe 4061, or --blf-airframe), BLF COMP=0 (4061), PX4 tuned (4062), PX4 default (4062, factory
gains, only MPC_Z_VEL_MAX_DN 3 m/s). Cases: hover (BLF_SCEN 2) and
the S1 helix (BLF_SCEN 1) without the synthetic S1 disturbances (BLF_DIST_SCALE 0). Wind lateral to the helix
(BLF_WIND_DIR 90: toward +y). Every flight flies the four wind profiles in sequence: 3, 6, 9 m/s constant and
6 m/s with the 1-cosine gust sequence (gust sweep, --winds: 6 m/s + gusts of +-3, +-6, +-9 m/s and 9 m/s + gusts of
+-6 m/s, BLF_WIND_GAMP); before every scenario the mean wind ramps (BLF_WIND_TC) and settles.

Metrics of every scenario: those of S1/S2 (s1_metrics) plus, for the BLF, the estimate Dv_hat against the
aerodynamic acceleration actually applied (blf_aero force / m): mean error, RMS error, correlation (lateral axis).

usage: run_S3.py [--reps 3] [--speed 3] [--instances 4] [--tag S3]
                 [--safe-ext 0|1] [--ctrls 'BLF paper,BLF COMP=0'] [--cases helix] [--single] [--param NAME=VALUE]
                 [--winds '6 m/s;6 m/s + gusts'] [--seed-base N]
   --safe-ext sets BLF_SAFE_EXT of the BLF controllers (default: the firmware default); --single flies every wind
   profile in its own flight (no contamination of a scenario by a loss of control in the previous one).
"""
import argparse
import json
import os
import queue
import shutil
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import blf_flight as bf
import sitl_tune as st
import s1_metrics
from paths import ROOT
from ulog_tools import load, vec

S = os.path.dirname(os.path.abspath(__file__))
WINDS = [dict(label='3 m/s', spd=3.0, gust=0), dict(label='6 m/s', spd=6.0, gust=0), dict(label='9 m/s', spd=9.0, gust=0),
         dict(label='6 m/s + gusts', spd=6.0, gust=1),
         # gust-intensity sweep (BLF_WIND_GAMP: amplitude of the +A, -A, +A 1-cosine gusts; '6 m/s + gusts' is A = 3)
         dict(label='6 m/s + gusts +-3', key='6g3', spd=6.0, gust=1, gamp=3.0),
         dict(label='6 m/s + gusts +-6', key='6g6', spd=6.0, gust=1, gamp=6.0),
         dict(label='6 m/s + gusts +-9', key='6g9', spd=6.0, gust=1, gamp=9.0),
         dict(label='9 m/s + gusts +-6', key='9g6', spd=9.0, gust=1, gamp=6.0)]
BASE_WINDS = [w for w in WINDS if 'key' not in w]     # default campaign profiles (the sweep only with --winds)
CASES = {'hover': 2, 'helix': 1}
SETTLE = 7.0          # wind ramp (BLF_WIND_TC 1 s) and settling before every scenario [s]


SAFE_EXT = None      # BLF_SAFE_EXT of the BLF controllers (None: firmware default)
EXTRA = {}           # additional parameters of the BLF controllers (--param NAME=VALUE)
BLF_AF = '4061'      # airframe of the BLF controllers (--blf-airframe; 4063: xi-barrier law)


def controllers():
    px4 = st.gain_params(st.load_gains(os.path.join(ROOT, 'results', 'px4_tuned.json')))
    px4['MPC_Z_VEL_MAX_DN'] = 3.0
    ext = ({} if SAFE_EXT is None else {'BLF_SAFE_EXT': int(SAFE_EXT)}) | EXTRA
    return {'BLF paper': (BLF_AF, {'BLF_COMP': 1, 'BLF_OF': 1, **ext}),
            'BLF COMP=0': (BLF_AF, {'BLF_COMP': 0, 'BLF_OF': 1, **ext}),
            'PX4 tuned': ('4062', px4),
            # factory PX4 (x500 defaults of airframe 4062: no gain set) except MPC_Z_VEL_MAX_DN (default 1.5 m/s,
            # below the descent of the helix)
            'PX4 default': ('4062', {'MPC_Z_VEL_MAX_DN': 3.0})}


def sitl(cmd, inst, airframe, speed, seed=None):
    env = dict(os.environ, SIM_SPEED=str(speed), BLF_AIRFRAME=airframe)
    if seed is not None:
        env['BLF_SEED'] = str(int(seed))
    return subprocess.run([os.path.join(S, 'sitl_multi.sh'), cmd, str(inst)], env=env, capture_output=True, text=True)


def fly(ctrl, case, rep, inst, speed, tag, winds=None, seed=None):
    winds = winds or BASE_WINDS
    airframe, params = controllers()[ctrl]
    sitl('stop', inst, airframe, speed)
    r = sitl('start', inst, airframe, speed, seed=seed)
    if 'ready' not in r.stdout:
        sitl('stop', inst, airframe, speed)
        return None, 0
    name = f"{tag}_{ctrl.replace(' ', '_').replace('=', '')}_{case}_r{rep}_i{inst}"
    flown = 0
    try:
        v = bf.Vehicle(f'udpin:127.0.0.1:{14540 + inst}')
        wait = (lambda s, cond=None: v.spin_sim(s, cond, wall_timeout=20 * s / speed + 60))
        base = {**params, 'BLF_CMD': 0, 'BLF_WIND_EN': 1, 'BLF_WIND_SPD': 0.0, 'BLF_WIND_DIR': 90.0, 'BLF_WIND_GUST': 0,
                'BLF_WIND_TC': 1.0, 'BLF_DIST_SCALE': 0.0, 'BLF_SCEN': CASES[case]}
        for k, val in base.items():
            v.set_param(k, val)
        v.spin(60, lambda x: x.get_type() == 'SYS_STATUS' and
               x.onboard_control_sensors_health & bf.mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
        t_start = time.time()
        v.command(bf.mavutil.mavlink.MAV_CMD_DO_SET_MODE, bf.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  bf.PX4_MAIN_MODE_OFFBOARD)
        if v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) != 0:
            raise RuntimeError('arming failed')
        wait(8.0)
        s1t = 6.0 + 2.0
        for w in winds:
            if not v.armed or not np.isfinite(v.z) or v.z > -0.5:
                break
            v.set_param('BLF_WIND_GUST', int(w['gust']))
            v.set_param('BLF_WIND_GAMP', float(w.get('gamp', 3.0)))
            v.set_param('BLF_WIND_SPD', float(w['spd']))
            wait(SETTLE)
            v.set_param('BLF_CMD', 1)
            wait(s1t + 0.5)
            v.set_param('BLF_CMD', 0)
            flown += 1
        if v.armed:
            v.set_param('BLF_WIND_SPD', 0.0)
            wait(4.0)
            v.set_param('BLF_CMD', 2)
            wait(60, lambda x: not v.armed)
            if v.armed:
                v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
                v.spin(2)
        time.sleep(2.0)
        log = bf.newest_log(t_start - 5, st.log_root(inst))
        dst = os.path.join(ROOT, 'logs', 'S3', f'{name}.ulg')
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if log:
            shutil.copy2(log, dst)
        v.m.close()
    except Exception as e:  # noqa: BLE001
        print(f'flight error {name}:', e, flush=True)
        dst = None
    sitl('stop', inst, airframe, speed)
    return dst, flown


def segments(b):
    ts = b['t_scen']
    starts = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    return [(i0, starts[k + 1] if k + 1 < len(starts) else len(ts)) for k, i0 in enumerate(starts)]


def wind_metrics(d, sub, m_vehicle):
    """Dv_hat against the applied aerodynamic acceleration (blf_aero / m), scenario window t in [0, 6]."""
    a = d.get('blf_aero')
    if a is None or len(a['t']) < 10:
        return {}
    t = sub['t_scen']
    w = (t >= 0) & (t <= 6.0)
    tw = sub['t'][w]
    acc = np.column_stack([np.interp(tw, a['t'], a[f'force_ned[{k}]']) for k in range(3)]) / m_vehicle
    wind = np.column_stack([np.interp(tw, a['t'], a[f'wind_ned[{k}]']) for k in range(3)])
    dvh = np.column_stack([sub[f'dv_hat[{k}]'][w] for k in range(3)])
    err = dvh - acc
    out = dict(aero_acc_mean=[float(x) for x in acc.mean(0)], aero_acc_max=[float(x) for x in np.abs(acc).max(0)],
               wind_mean=[float(x) for x in wind.mean(0)], wind_max=float(np.linalg.norm(wind, axis=1).max()),
               dvhat_mean=[float(x) for x in dvh.mean(0)], dvhat_err_mean=[float(x) for x in err.mean(0)],
               dvhat_err_rms=[float(x) for x in np.sqrt(np.mean(err ** 2, 0))])
    if np.std(acc[:, 1]) > 1e-6 and np.std(dvh[:, 1]) > 1e-6:
        out['dvhat_corr_y'] = float(np.corrcoef(acc[:, 1], dvh[:, 1])[0, 1])
    return out


def analyze(log, ctrl, case, rep, winds=None):
    winds = winds or BASE_WINDS
    d = load(log, s1_metrics.TOPICS + ['blf_aero'])
    b, P = d['blf_debug'], d['_params']
    rows = []
    for k, (i0, i1) in enumerate(segments(b)[:len(winds)]):
        sub = {f: v[i0:i1] for f, v in b.items() if isinstance(v, np.ndarray) and len(v) == len(b['t_scen'])}
        m = s1_metrics.metrics_from_debug(sub, P, gt=d.get('vehicle_local_position_groundtruth'),
                                          lpos=d.get('vehicle_local_position'), att_gt=d.get('vehicle_attitude_groundtruth'))
        m.update(wind_metrics(d, sub, P.get('BLF_MASS', 2.0643)))
        m.update(controller=ctrl, case=case, rep=rep, wind=winds[k]['label'], log=os.path.relpath(log, ROOT), seg=k)
        rows.append(m)
    return rows


def pre_start_lost(log, seg):
    """True if scenario `seg` of the log starts after a loss of control (tilt > 25 deg or |e_p| > 5 m in the second
    before t = 0): a previous scenario of the same flight did not recover."""
    b = load(log, ['blf_debug'])['blf_debug']
    ts = b['t_scen']
    st = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    if seg >= len(st):
        return True
    pre = slice(max(st[seg] - 1000, 0), st[seg])
    tilt = np.degrees(np.abs(np.c_[b['theta[0]'][pre], b['theta[1]'][pre]]).max())
    return tilt > 25.0 or np.linalg.norm(vec(b, 'e_p')[pre], axis=1).max() > 5.0


def refly(a):
    """Fly again, one per flight, the scenarios that started after a loss of control (or were not flown)."""
    path = os.path.join(ROOT, 'results', f'{a.tag}_runs.json')
    D = json.load(open(path))
    rows = D['rows']
    todo = []
    for c in controllers():
        for case in CASES:
            for r in range(a.reps):
                for w in BASE_WINDS:
                    ms = [m for m in rows if m['controller'] == c and m['case'] == case and m['rep'] == r and m['wind'] == w['label']]
                    if not ms or pre_start_lost(os.path.join(ROOT, ms[0]['log']), ms[0]['seg']):
                        todo.append((c, case, r, w))
    print('re-flying', len(todo), 'scenarios:', [(c, case, r, w['label']) for c, case, r, w in todo], flush=True)
    insts = queue.Queue()
    for i in range(1, a.instances + 1):
        insts.put(i)

    def work(job):
        c, case, r, w = job
        for attempt in range(3):
            inst = insts.get()
            try:
                log, flown = fly(c, case, r, inst, a.speed, a.tag + '_refly', winds=[w])
            finally:
                insts.put(inst)
            if log and flown > 0:
                new = analyze(log, c, case, r, winds=[w])
                for m in new:
                    m['refly'] = 1
                print(f"refly {c} {case} rep {r} {w['label']}: RMS {new[0].get('rms_ep', np.nan) * 1e3:.0f} mm r {new[0].get('r_max', np.nan):.2f}",
                      flush=True)
                return job, new
        return job, []

    with ThreadPoolExecutor(max_workers=a.instances) as ex:
        res = list(ex.map(work, todo))
    for (c, case, r, w), new in res:
        rows = [m for m in rows if not (m['controller'] == c and m['case'] == case and m['rep'] == r and m['wind'] == w['label'])]
        rows += new
    D['rows'] = rows
    D['reflown'] = [[c, case, r, w['label']] for (c, case, r, w), _ in res]
    json.dump(D, open(path, 'w'), indent=1, default=float)
    print('updated', path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--refly', action='store_true', help='re-fly (one per flight) the scenarios that started after a loss of control')
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--speed', type=float, default=3.0)
    ap.add_argument('--instances', type=int, default=4)
    ap.add_argument('--tag', default='S3')
    ap.add_argument('--safe-ext', type=int, default=None, help='BLF_SAFE_EXT of the BLF controllers')
    ap.add_argument('--blf-airframe', default='4061', help='airframe of the BLF controllers (4063: xi-barrier law)')
    ap.add_argument('--ctrls', default='', help='comma-separated subset of the controllers')
    ap.add_argument('--cases', default='', help='comma-separated subset of the cases (hover, helix)')
    ap.add_argument('--single', action='store_true', help='one wind profile per flight')
    ap.add_argument('--param', action='append', default=[], help='NAME=VALUE for the BLF controllers (e.g. BLF_TILT_MAX=45.0)')
    ap.add_argument('--winds', default='', help="subset of the wind profiles, labels separated by ';' (e.g. '6 m/s;6 m/s + gusts')")
    ap.add_argument('--seed-base', type=int, default=None, help='simulation seed of job j: seed_base + j (retries + 100)')
    a = ap.parse_args()
    global SAFE_EXT, BLF_AF
    SAFE_EXT = a.safe_ext
    BLF_AF = a.blf_airframe
    EXTRA.update({k: bf.parse_value(v) for k, v in (kv.split('=') for kv in a.param)})
    if a.refly:
        refly(a)
        return
    ctrls = [c for c in controllers() if not a.ctrls or c in a.ctrls.split(',')]
    cases = [c for c in CASES if not a.cases or c in a.cases.split(',')]
    winds = [w for w in (WINDS if a.winds else BASE_WINDS) if not a.winds or w['label'] in a.winds.split(';')]
    jobs = [(c, case, r, [w] if a.single else (winds if a.winds else None)) for c in ctrls for case in cases for r in range(a.reps)
            for w in (winds if a.single else [None])]
    jobs = [job + (None if a.seed_base is None else a.seed_base + k,) for k, job in enumerate(jobs)]
    insts = queue.Queue()
    for i in range(1, a.instances + 1):
        insts.put(i)
    t0 = time.time()

    def work(job):
        c, case, r, winds, seed0 = job
        for attempt in range(3):
            inst = insts.get()
            seed = None if seed0 is None else seed0 + 100 * attempt
            try:
                log, flown = fly(c, case, r, inst, a.speed, a.tag + (f"_{winds[0].get('key') or winds[0]['label'].replace(' ', '').replace('/', '').replace('+', 'g')}"
                                                                     if a.single else ''), winds=winds, seed=seed)
            finally:
                insts.put(inst)
            if log and flown > 0:
                rows = analyze(log, c, case, r, winds=winds)
                for m in rows:
                    m['seed'] = seed
                print(f'{c:10s} {case:5s} rep {r}: ' + ' | '.join(
                    f"{m['wind']}: RMS {m.get('rms_ep', np.nan) * 1e3:.0f} mm r {m.get('r_max', np.nan):.2f}" for m in rows), flush=True)
                return rows
            print(f'{c} {case} rep {r}: flight failed (attempt {attempt})', flush=True)
        return []

    with ThreadPoolExecutor(max_workers=a.instances) as ex:
        res = list(ex.map(work, jobs))
    rows = [m for rr in res for m in rr]
    out = os.path.join(ROOT, 'results', f'{a.tag}_runs.json')
    json.dump(dict(tag=a.tag, winds=winds, cases=cases, rows=rows, wall_time_s=time.time() - t0, safe_ext=a.safe_ext,
                   single=a.single, params=EXTRA, seed_base=a.seed_base), open(out, 'w'), indent=1, default=float)
    print('written', out)


if __name__ == '__main__':
    main()
