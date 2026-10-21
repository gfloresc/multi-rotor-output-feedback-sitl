#!/usr/bin/env python3
"""Gain search for blf_control in SITL (spec Sec. 6), several candidates per flight.

One flight: takeoff with the baseline gains -> for each candidate: baseline gains, settle ->
candidate gains, settle -> S1 (BLF_CMD=1) for BLF_S1_T + braking -> back to the baseline gains.
The ULog is segmented by scenario (blf_debug.t_scen restarts at 0) and every segment is scored
with s1_metrics (spec cost: RMS|e_p| + max|e_p| (t > 1 s) + penalties on bound ratios > 0.92,
RMS e_Theta, torque variation, allocator saturation; failed segments get a large cost).
If the vehicle is lost the SITL is restarted and the remaining candidates are flown again.

Modes:
  eval   --gains json|file [--scales 0,0.5,1]          evaluate one gain set at several scales
  search --x0 json|file --iters N --popsize P --batch B CMA-ES in log-space

Results are appended to results/tuning/<tag>.jsonl (the search log).
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

from paths import ROOT
import blf_flight as bf
import s1_metrics

S = os.path.dirname(os.path.abspath(__file__))
TUNE_DIR = os.path.join(ROOT, 'results', 'tuning')

# gain name -> PX4 parameter(s)
PMAP = dict(k1='BLF_K_X', k2='BLF_K_Y', k3='BLF_K_Z', s1='BLF_SIG_X', s2='BLF_SIG_Y', s3='BLF_SIG_Z',
            kap1='BLF_KAP_R', kap2='BLF_KAP_P', kap3='BLF_KAP_Y', mu1='BLF_MU_R', mu2='BLF_MU_P', mu3='BLF_MU_Y',
            wf='BLF_WF', wf_yaw='BLF_WF_YAW', eps_a='BLF_EPS_A', eps_b='BLF_EPS_B', vmax='BLF_FLT_VMAX',
            amax_rp='BLF_FLT_AMAX_RP', amax_y='BLF_FLT_AMAX_Y', tilt='BLF_TILT_MAX', u3min='BLF_U3_MIN',
            tau_mot='BLF_TAU_MOT', tau_mot_y='BLF_TAU_MOT_Y', comp='BLF_COMP', comp_mask='BLF_COMP_MASK', of='BLF_OF', obs_alloc='BLF_OBS_ALLOC',
            ppred='BLF_PPRED', vprio='BLF_SAT_VPRIO', exact_map='BLF_EXACT_MAP', tilt_meas_yaw='BLF_TILT_MEASYAW',
            b1='BLF_B_X', b2='BLF_B_Y', b3='BLF_B_Z', gam1='BLF_GAM_X', gam2='BLF_GAM_Y', gam3='BLF_GAM_Z',
            sigb1='BLF_SIGB_X', sigb2='BLF_SIGB_Y', sigb3='BLF_SIGB_Z')
# PX4 cascade gains (S2, airframe 4062): search name -> PX4 parameters (roll and pitch tied), clamps
PX4MAP = dict(rp_rate_p=['MC_ROLLRATE_P', 'MC_PITCHRATE_P'], rp_rate_i=['MC_ROLLRATE_I', 'MC_PITCHRATE_I'],
              rp_rate_d=['MC_ROLLRATE_D', 'MC_PITCHRATE_D'], y_rate_p=['MC_YAWRATE_P'], y_rate_i=['MC_YAWRATE_I'],
              rp_att_p=['MC_ROLL_P', 'MC_PITCH_P'], y_att_p=['MC_YAW_P'], xy_p=['MPC_XY_P'],
              xy_vel_p=['MPC_XY_VEL_P_ACC'], xy_vel_i=['MPC_XY_VEL_I_ACC'], xy_vel_d=['MPC_XY_VEL_D_ACC'],
              z_p=['MPC_Z_P'], z_vel_p=['MPC_Z_VEL_P_ACC'], z_vel_i=['MPC_Z_VEL_I_ACC'], z_vel_d=['MPC_Z_VEL_D_ACC'],
              tilt_max=['MPC_TILTMAX_AIR'], rp_rate_max=['MC_ROLLRATE_MAX', 'MC_PITCHRATE_MAX'])
PX4_CLAMP = dict(tilt_max=(10.0, 70.0), rp_rate_max=(60.0, 1800.0))
INT_PARAMS = {'BLF_COMP', 'BLF_COMP_MASK', 'BLF_OF', 'BLF_OBS_ALLOC', 'BLF_PPRED', 'BLF_SAT_VPRIO', 'BLF_EXACT_MAP',
              'BLF_TILT_MEASYAW'}
# maximum collective thrust of the airframe (BLF_FMAX): 4060 x500_blf, 4061-4063 x500_blf_tw35 (paths.sh BLF_AIRFRAME)
F_MAX = 70.854 if os.environ.get('BLF_AIRFRAME', '4060') in ('4061', '4062', '4063') else 34.194


ALIASES = dict(kaprp=('kap1', 'kap2'), murp=('mu1', 'mu2'))


def expand_aliases(g):
    g = dict(g)
    for a, names in ALIASES.items():
        if a in g:
            for n in names:
                g[n] = g[a]
    return g


def gain_params(g):
    g = expand_aliases(g)
    p = {PMAP[k]: (int(v) if PMAP[k] in INT_PARAMS else float(v)) for k, v in g.items() if k in PMAP}
    for k, v in g.items():
        if k in PX4MAP:
            lo, hi = PX4_CLAMP.get(k, (0.0, float('inf')))
            for name in PX4MAP[k]:
                p[name] = float(min(max(float(v), lo), hi))
    if 'Tmax_frac' in g:
        p['BLF_T_MAX'] = float(g['Tmax_frac']) * F_MAX
    for i, ax in enumerate('XYZ'):
        # sbr_i: barrier damping as a fraction of sigma_i (sigma^b_i = sbr_i sigma_i, sbr_i in (0, 1])
        if f'sbr{i+1}' in g:
            p[f'BLF_SIGB_{ax}'] = float(g[f'sbr{i+1}']) * float(g[f's{i+1}'])
    return p


def sitl(cmd, speed, inst=0, seed=None):
    env = dict(os.environ, SIM_SPEED=str(speed))
    if seed is not None:
        env['BLF_SEED'] = str(int(seed))
    if inst == 0 and not os.environ.get('BLF_MULTI0'):
        return subprocess.run([os.path.join(S, 'sitl.sh'), cmd], env=env, capture_output=True, text=True)
    r = subprocess.run([os.path.join(S, 'sitl_multi.sh'), cmd, str(inst)], env=env, capture_output=True, text=True)
    r.stdout = r.stdout.replace(f'SITL {inst} ready', 'SITL ready')
    return r


def log_root(inst):
    from paths import PX4
    multi = inst > 0 or os.environ.get('BLF_MULTI0')
    return f'{PX4}/build/px4_sitl_default/rootfs' + (f'/inst{inst}' if multi else '') + '/log'


class Flight:
    """One SITL flight evaluating a list of (candidate gains, scale) items."""

    def __init__(self, baseline, speed, settle=4.0, pre=1.0, extra=None, inst=0):
        self.baseline, self.speed, self.settle, self.pre = baseline, speed, settle, pre
        self.extra = extra or {}
        self.inst = inst

    def run(self, items, name):
        v = bf.Vehicle(f'udpin:127.0.0.1:{14540 + self.inst}')
        wait = (lambda s, cond=None: v.spin_sim(s, cond, wall_timeout=20 * s / self.speed + 60))
        base = gain_params(self.baseline)
        for k, val in {**self.extra, **base, 'BLF_CMD': 0}.items():
            v.set_param(k, val)
        v.spin(60, lambda x: x.get_type() == 'SYS_STATUS' and
               x.onboard_control_sensors_health & bf.mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
        t_start = time.time()
        v.command(bf.mavutil.mavlink.MAV_CMD_DO_SET_MODE, bf.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  bf.PX4_MAIN_MODE_OFFBOARD)
        if v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) != 0:
            raise RuntimeError('arming failed')
        wait(5.0 + 3.0)
        flown = 0
        s1t = float(self.extra.get('BLF_S1_T', 6.0)) + float(self.extra.get('BLF_S1_BRK', 2.0))
        for g, scale in items:
            if not v.armed or not np.isfinite(v.z) or v.z > -0.5:
                break
            for k, val in base.items():
                v.set_param(k, val)
            v.set_param('BLF_DIST_SCALE', float(scale))
            wait(self.settle)
            for k, val in gain_params(g).items():
                v.set_param(k, val)
            wait(self.pre)
            v.set_param('BLF_CMD', 1)
            wait(s1t + 0.5)
            v.set_param('BLF_CMD', 0)
            flown += 1
        # back to the baseline and land
        armed_after = v.armed
        if v.armed:
            for k, val in base.items():
                v.set_param(k, val)
            wait(2.0)
            v.set_param('BLF_CMD', 2)
            wait(60, lambda x: not v.armed)
            if v.armed:
                v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
                v.spin(2)
        time.sleep(2.0)
        log = bf.newest_log(t_start - 5, log_root(self.inst))
        dst = os.path.join(ROOT, 'logs', 'tuning', f'{name}.ulg')
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if log:
            import shutil
            shutil.copy2(log, dst)
        v.m.close()
        return dst if log else None, flown, armed_after


def segment_metrics(log, n_expected):
    """Split the log into scenario segments and score each (same definitions as s1_metrics)."""
    from ulog_tools import load
    d = load(log, s1_metrics.TOPICS)
    b = d['blf_debug']
    ts = b['t_scen']
    starts = np.where((ts[1:] >= 0) & (ts[:-1] < 0))[0] + 1
    out = []
    for k, i0 in enumerate(starts[:n_expected]):
        i1 = starts[k + 1] if k + 1 < len(starts) else len(ts)
        sub = {f: v[i0:i1] for f, v in b.items() if isinstance(v, np.ndarray) and len(v) == len(ts)}
        m = s1_metrics.metrics_from_debug(sub, d['_params'], gt=d.get('vehicle_local_position_groundtruth'),
                                          lpos=d.get('vehicle_local_position'),
                                          att_gt=d.get('vehicle_attitude_groundtruth'))
        m['log'] = os.path.relpath(log, ROOT)
        m['seg'] = int(k)
        out.append(m)
    return out


def fly_batch(batch_items, args, baseline, tag, extra, inst, seed=None):
    """Fly one batch on SITL instance `inst` (simulation random seed `seed`, None: Gazebo default); return
    (metrics list, flown, armed_after)."""
    sitl('stop', args.speed, inst)
    r = sitl('start', args.speed, inst, seed=seed)
    if 'SITL ready' not in r.stdout:
        print(f'SITL {inst} did not start:', r.stdout.strip(), flush=True)
        sitl('stop', args.speed, inst)
        return [], 0, False
    name = f'{tag}_i{inst}_{int(time.time() * 1000) % 100000000}'
    try:
        log, flown, armed = Flight(baseline, args.speed, extra=extra, inst=inst).run(batch_items, name)
    except Exception as e:  # noqa: BLE001
        print(f'flight error (instance {inst}):', e, flush=True)
        log, flown, armed = None, 0, False
    sitl('stop', args.speed, inst)
    segs = segment_metrics(log, flown) if log else []
    for m in segs:
        m['seed'] = seed
    return segs, flown, armed


def evaluate(items, args, baseline, tag, extra):
    """Fly all items (batches of args.batch, in parallel on args.instances SITL instances)."""
    from concurrent.futures import ThreadPoolExecutor
    results = [None] * len(items)
    for attempt in range(4):
        todo = [i for i in range(len(items)) if results[i] is None]
        if not todo:
            break
        batches = [todo[k:k + args.batch] for k in range(0, len(todo), args.batch)]
        insts = list(range(1, args.instances + 1)) if args.instances > 1 else [getattr(args, 'inst', 0)]

        def work(bi):
            batch = batches[bi]
            inst = insts[bi % len(insts)]
            base = getattr(args, 'seed_base', None)
            seed = None if base is None else base + batch[0] + 100 * attempt
            return batch, fly_batch([items[i] for i in batch], args, baseline, tag, extra, inst, seed=seed)

        with ThreadPoolExecutor(max_workers=len(insts)) as ex:
            # one batch per instance at a time
            pending = list(range(len(batches)))
            while pending:
                wave, pending = pending[:len(insts)], pending[len(insts):]
                for batch, (segs, flown, armed) in ex.map(work, wave):
                    for j, i in enumerate(batch):
                        if j < len(segs):
                            results[i] = segs[j]
                        elif j == len(segs) and not armed and flown > 0:
                            results[i] = dict(ok=0, J=1e3, reason='vehicle lost')
    for i in range(len(items)):
        if results[i] is None:
            results[i] = dict(ok=0, J=1e3, reason='not flown')
    return results


XI = None   # law with the barrier on xi: dict(lp, mv, bmin) (--xi-lp/--xi-mv/--xi-bmin)


def xi_bounds(g):
    """b_i = mv_i - 2 k_i lp_i^3 / (3 sqrt 3) (mv, lp fixed); k_i clipped so that b_i >= bmin_i."""
    g = dict(g)
    for i in range(3):
        # fractions sbr_i in (0, 1]: reflected at 1 (log-space search)
        if f'sbr{i+1}' in g and g[f'sbr{i+1}'] > 1.0:
            g[f'sbr{i+1}'] = float(round(1.0 / g[f'sbr{i+1}'], 6))
    if XI is None:
        return g
    c = 2.0 / (3.0 * np.sqrt(3.0))
    for i in range(3):
        kmax = (XI['mv'][i] - XI['bmin'][i]) / (c * XI['lp'][i] ** 3)
        k = min(float(g[f'k{i+1}']), kmax)
        g[f'k{i+1}'] = float(round(k, 6))
        g[f'b{i+1}'] = float(round(XI['mv'][i] - c * k * XI['lp'][i] ** 3, 6))
    return g


def cost(m):
    if not m or not m.get('ok'):
        return 1e3
    return m['J'] + (50.0 * sum(max(0.0, r - 1.0) for r in m['r_ep'] + m['r_ev'] + m['r_eT'] + m.get('r_xi', [])))


def bound_excess(m):
    return sum(max(0.0, r - 1.0) for r in m['r_ep'] + m['r_ev'] + m['r_eT'] + m.get('r_xi', []))


def cost_worst_rms(ms, ref):
    """Worst-case RMS |e_p| over the repeats of one scale, relative to ref; any bound exit (or a loss) is
    infeasible: 10 + 10 x total excess, above every feasible candidate."""
    if any(not m or not m.get('ok') for m in ms):
        return 1e3
    exc = sum(bound_excess(m) for m in ms)
    if exc > 0.0:
        return 10.0 + 10.0 * exc
    return max(m['rms_ep'] for m in ms) / ref


def load_gains(s):
    if s.strip().startswith('{'):
        return json.loads(s)
    g = json.load(open(s))
    return g.get('gains', g)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['eval', 'search'])
    ap.add_argument('--gains', default='')
    ap.add_argument('--baseline', default='', help='gains flown between candidates (default: --gains / --x0)')
    ap.add_argument('--scales', default='0.5')
    ap.add_argument('--x0', default='')
    ap.add_argument('--iters', type=int, default=6)
    ap.add_argument('--popsize', type=int, default=8)
    ap.add_argument('--sigma0', type=float, default=0.25)
    ap.add_argument('--vary', default='', help='comma list of gain names to search (default: all in x0)')
    ap.add_argument('--batch', type=int, default=8, help='candidates per flight')
    ap.add_argument('--speed', type=float, default=3.0)
    ap.add_argument('--instances', type=int, default=1, help='parallel SITL instances (1: the default instance 0)')
    ap.add_argument('--inst', type=int, default=0, help='instance used when --instances 1')
    ap.add_argument('--tag', default='sitl')
    ap.add_argument('--param', action='append', default=[], help='fixed NAME=VALUE for all flights')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--reps', type=int, default=1, help='repeats of every (candidate, scale)')
    ap.add_argument('--cost', choices=['spec', 'worst_rms'], default='spec',
                    help='spec: mean of the spec cost J; worst_rms: worst RMS over repeats / --rms-ref, bounds hard')
    ap.add_argument('--rms-ref', default='', help='worst_rms: reference RMS per scale, e.g. 1.0:0.188,0.3:0.065')
    ap.add_argument('--xi-lp', default='', help='law with the barrier on xi: fixed lp (x,y,z); b from k and --xi-mv')
    ap.add_argument('--xi-mv', default='', help='fixed velocity bounds mv (x,y,z)')
    ap.add_argument('--xi-bmin', default='', help='lower limits of b (x,y,z): |xi(0)| with margin')
    ap.add_argument('--stds', default='', help='per-variable step factors of the search, e.g. sbr1:4,sbr2:4')
    a = ap.parse_args()
    global XI
    if a.xi_lp:
        XI = {k: [float(v) for v in getattr(a, f'xi_{k}').split(',')] for k in ('lp', 'mv', 'bmin')}
    os.makedirs(TUNE_DIR, exist_ok=True)
    extra = {}
    for kv in a.param:
        k, val = kv.split('=')
        extra[k] = bf.parse_value(val)
    logf = open(os.path.join(TUNE_DIR, f'{a.tag}.jsonl'), 'a')
    scales = [float(x) for x in a.scales.split(',')]

    if a.mode == 'eval':
        g = xi_bounds(load_gains(a.gains))
        base = xi_bounds(load_gains(a.baseline)) if a.baseline else g
        items = [(g, s) for s in scales]
        res = evaluate(items, a, base, a.tag, extra)
        for (gg, s), m in zip(items, res):
            logf.write(json.dumps(dict(mode='eval', scale=s, gains=gg, J=cost(m), m=m)) + '\n')
            print(f'scale {s:.2f}: J={cost(m):.3f}', s1_metrics.summary(m), flush=True)
        return

    import cma
    rms_ref = {}
    if a.cost == 'worst_rms':
        rms_ref = {float(k): float(v) for k, v in (kv.split(':') for kv in a.rms_ref.split(','))}
        assert all(any(abs(s - k) < 1e-9 for k in rms_ref) for s in scales), 'missing --rms-ref for a scale'
        rms_ref = {s: next(v for k, v in rms_ref.items() if abs(s - k) < 1e-9) for s in scales}
    g0 = xi_bounds(load_gains(a.x0))
    base = xi_bounds(load_gains(a.baseline)) if a.baseline else g0
    names = [n for n in (a.vary.split(',') if a.vary else g0.keys())
             if n in PMAP or n in ALIASES or n in PX4MAP or n == 'Tmax_frac' or n.startswith('sbr')]
    x0 = np.log([g0[n] for n in names])
    opts = {'popsize': a.popsize, 'seed': a.seed, 'verbose': -9}
    if a.stds:
        f = {k: float(v) for k, v in (kv.split(':') for kv in a.stds.split(','))}
        opts['CMA_stds'] = [f.get(n, 1.0) for n in names]
    es = cma.CMAEvolutionStrategy(x0, a.sigma0, opts)
    best = (np.inf, None, None)
    for it in range(a.iters):
        X = es.ask()
        G = []
        for x in X:
            g = dict(g0)
            g.update({n: float(round(np.exp(v), 6)) for n, v in zip(names, x)})
            G.append(xi_bounds(g))
        items = [(g, s) for g in G for s in scales for _ in range(a.reps)]
        res = evaluate(items, a, base, a.tag, extra)
        Js = []
        per = len(scales) * a.reps
        for ci, g in enumerate(G):
            ms = res[ci * per:(ci + 1) * per]
            if a.cost == 'worst_rms':
                # worst repeat of each scale relative to its reference, worst scale; bound exits infeasible
                J = max(cost_worst_rms(ms[si * a.reps:(si + 1) * a.reps], rms_ref[s]) for si, s in enumerate(scales))
            else:
                # mean over the repeats of each scale (penalizes erratic candidates), worst scale
                J = max(float(np.mean([cost(m) for m in ms[si * a.reps:(si + 1) * a.reps]])) for si in range(len(scales)))
            Js.append(J)
            logf.write(json.dumps(dict(mode='search', it=it, gains=g, J=J, scales=scales, m=ms)) + '\n')
            if J < best[0]:
                best = (J, g, ms)
        logf.flush()
        es.tell(X, Js)
        print(f'it {it}: best {best[0]:.3f}, gen min {min(Js):.3f} median {np.median(Js):.3f}', flush=True)
        with open(os.path.join(TUNE_DIR, f'{a.tag}_best.json'), 'w') as f:
            json.dump(dict(J=best[0], gains=best[1], m=best[2]), f, indent=1)
    print('best', json.dumps(best[1]))


if __name__ == '__main__':
    main()
