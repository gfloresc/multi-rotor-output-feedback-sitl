#!/usr/bin/env python3
"""Quick hover analysis of a blf_control ULog (Section 9.1: hover thrust, observers, timing)."""
import sys
import numpy as np
from ulog_tools import gt_base_position, load, vec

f = sys.argv[1]
d = load(f, ['blf_debug', 'hover_thrust_estimate', 'actuator_motors', 'vehicle_local_position_groundtruth',
             'vehicle_local_position', 'vehicle_attitude_groundtruth'])
b = d['blf_debug']
t = b['t']
st = b['state']
p = d['_params']
print(f'{f}: {len(t)} samples, {t[-1] - t[0]:.1f} s')
dt = b['dt'][1:]
dt = dt[dt > 0]
print('dt: median %.5f  min %.5f  max %.5f  frac(|dt-1ms|>0.1ms) %.4f' % (np.median(dt), dt.min(), dt.max(),
                                                                         np.mean(np.abs(dt - 0.001) > 1e-4)))
dp = b['dt_pos'][b['dt_pos'] > 0]
print('position updates: %d, T median %.4f min %.4f max %.4f' % (len(dp), np.median(dp), dp.min(), dp.max()))
for s, n in [(1, 'takeoff'), (2, 'hover'), (3, 'land'), (4, 'touchdown')]:
    i = st == s
    if i.any():
        print(f'  {n:9s}: {i.sum() / 1000:.2f} s')
h = np.where(st == 2)[0]
h2 = h[h > h[0] + 2000]
m, g = p['BLF_MASS'], 9.80665
T, Ta, tn = b['thrust'][h2], b['thrust_applied'][h2], b['thrust_norm'][h2]
print('hover: T cmd %.3f N, applied %.3f N (m g = %.3f N); thrust_norm %.4f (MPC_THR_HOVER %.3f)'
      % (T.mean(), Ta.mean(), m * g, tn.mean(), p.get('MPC_THR_HOVER', float('nan'))))
ep = vec(b, 'e_p')[h2]
print('hover |e_p| RMS %.4f m, max %.4f m; e_p mean %s' % (np.sqrt(np.mean(np.sum(ep ** 2, 1))),
                                                          np.max(np.linalg.norm(ep, axis=1)), ep.mean(0).round(4)))
print('hover e_theta RMS', np.sqrt(np.mean(vec(b, 'e_theta')[h2] ** 2, 0)).round(5),
      ' theta mean', vec(b, 'theta')[h2].mean(0).round(4))
print('Dv_hat mean', vec(b, 'dv_hat')[h2].mean(0).round(4), ' std', vec(b, 'dv_hat')[h2].std(0).round(4))
print('DU_hat mean', vec(b, 'du_hat')[h2].mean(0).round(4), ' std', vec(b, 'du_hat')[h2].std(0).round(4))
print('tau RMS', np.sqrt(np.mean(vec(b, 'tau')[h2] ** 2, 0)).round(5), ' TV rate [N m/s]',
      (np.sum(np.abs(np.diff(vec(b, 'tau')[h2], axis=0)), 0) / (len(h2) / 1000)).round(3))
print('v_hat(update) - v_ekf RMS', np.sqrt(np.mean((vec(b, 'v_hat')[h2] - vec(b, 'v')[h2]) ** 2, 0)).round(4),
      '  (v used - v_ekf) RMS', np.sqrt(np.mean((vec(b, 'e_v_hat')[h2] - vec(b, 'e_v')[h2]) ** 2, 0)).round(4))
print('Upsilon_hat - Upsilon_gyro RMS', np.sqrt(np.mean((vec(b, 'upsilon_hat')[h2] - vec(b, 'upsilon')[h2]) ** 2, 0)).round(4))
sf = b['sat_flags'][h2].astype(np.int64)
print('sat flags in hover: any %.4f, OR = 0x%x' % (np.mean(sf != 0), np.bitwise_or.reduce(sf)))
if 'hover_thrust_estimate' in d:
    hte = d['hover_thrust_estimate']
    v = (hte['valid'] > 0) & (hte['t'] > t[h2][0]) & (hte['t'] < t[h2][-1])
    print('hover_thrust_estimate: %.4f' % hte['hover_thrust'][v].mean() if v.any() else 'hover_thrust_estimate not valid')
am = d['actuator_motors']
j = (am['t'] > t[h2][0]) & (am['t'] < t[h2][-1])
print('actuator_motors mean', [round(float(am[f'control[{k}]'][j].mean()), 4) for k in range(4)])
# quiet hover (first 8 s after settling, before any step test): yaw-channel disturbance estimate
hq = h2[:8000]
du3 = b['du_hat[2]'][hq]
print('quiet hover (%.1f s): |DU_hat_3| max %.4f RMS %.4f rad/s^2; |DU_hat| RMS %s' % (
    len(hq) / 1000, np.abs(du3).max(), np.sqrt(np.mean(du3 ** 2)), np.sqrt(np.mean(vec(b, 'du_hat')[hq] ** 2, 0)).round(4)))
# EKF position vs ground truth (Gazebo pose of base_link) over the hover
gt, lp = d.get('vehicle_local_position_groundtruth'), d.get('vehicle_local_position')
if gt is not None and lp is not None:
    pg = gt_base_position(gt, d.get('vehicle_attitude_groundtruth'))
    tl = lp['timestamp_sample'] * 1e-6 if 'timestamp_sample' in lp else lp['t']
    sel = (gt['t'] > t[h2][0]) & (gt['t'] < t[h2][-1])
    e = np.column_stack([np.interp(gt['t'][sel], tl, lp[a]) for a in 'xyz']) - pg[sel]
    n = np.linalg.norm(e, axis=1)
    print('EKF - ground truth in hover: mean %s mm, RMS %.2f mm, max %.2f mm; after removing the mean: RMS %.2f mm' % (
        (e.mean(0) * 1e3).round(2), np.sqrt(np.mean(n ** 2)) * 1e3, n.max() * 1e3,
        np.sqrt(np.mean(np.sum((e - e.mean(0)) ** 2, 1))) * 1e3))
