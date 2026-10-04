#!/usr/bin/env python3
"""Write results/params.txt from a blf_control ULog (gains, bounds, saturations, disturbance
amplitudes, vehicle constants, motor constant, normalization, PX4/Gazebo versions)."""
import os
import subprocess
import sys

from paths import PX4, ROOT
from ulog_tools import load

log = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, 'results', 'params.txt')
P = load(log, ['blf_debug'])['_params']


def git(*args, cwd=PX4):
    try:
        return subprocess.run(['git'] + list(args), cwd=cwd, capture_output=True, text=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return '?'


gz = subprocess.run(['gz', 'sim', '--versions'], capture_output=True, text=True).stdout.strip().splitlines()
g = lambda k: float(f"{P.get(k, float('nan')):.5g}")  # noqa: E731 (float32 params, 5 significant digits)
lines = [
    '# blf_control on the Gazebo x500 (PX4 SITL) - parameters of the final runs',
    f'# source log: {os.path.relpath(log, ROOT)}',
    '',
    '[versions]',
    f'PX4-Autopilot  {git("describe", "--tags", "--always")} (branch {git("rev-parse", "--abbrev-ref", "HEAD")})',
    f'gz models/worlds submodule  {git("rev-parse", "--short", "HEAD", cwd=PX4 + "/Tools/simulation/gz")}',
    f'Gazebo (gz sim)  {gz[0] if gz else "?"}',
    '',
    '[vehicle model: Gazebo x500 SDF, scripts/normalization.py]',
    f'm = {g("BLF_MASS"):.4f} kg',
    f'J = diag({g("BLF_JXX"):.5f}, {g("BLF_JYY"):.5f}, {g("BLF_JZZ"):.5f}) kg m^2',
    f'airframe {int(g("SYS_AUTOSTART"))}, thrust-to-weight {g("BLF_FMAX") / (g("BLF_MASS") * 9.80665):.2f}',
    f'rotors: +-0.174 m, kT = {g("BLF_FMAX") / 4e6:.6e} N/(rad/s)^2, w_max = 1000 rad/s ({g("BLF_FMAX") / 4:.4f} N), km = 0.016 m',
    'gz motor model: first order on rotor speed, 12.5 ms up / 25 ms down',
    '',
    '[normalization for the control allocator (CA geometry = SDF, THR_MDL_FAC 1, SIM_GZ_EC 0..1000)]',
    f'F_MAX = {g("BLF_FMAX"):.3f} N (thrust_norm 1)',
    f'TAU_MAX = ({g("BLF_TQMAX_X"):.4f}, {g("BLF_TQMAX_Y"):.4f}, {g("BLF_TQMAX_Z"):.4f}) N m (torque_norm 1)',
    f'MPC_THR_HOVER = {g("MPC_THR_HOVER"):.3f} (= m g / F_MAX)',
    '',
    '[applied-input (motor) model of the observers, identified with torque/thrust steps in hover]',
    f'BLF_TAU_MOT = {g("BLF_TAU_MOT"):.4f} s (roll/pitch/thrust: 1-3 ms delay + 17-19.5 ms first order)',
    f'BLF_TAU_MOT_Y = {g("BLF_TAU_MOT_Y"):.4f} s (yaw torque)',
    (f'BLF_OBS_ALLOC = {int(g("BLF_OBS_ALLOC"))} (observers: allocated thrust/torque from actuator_motors)' if 'BLF_OBS_ALLOC' in P
     else f'BLF_CA_FB = {int(g("BLF_CA_FB"))} (observers: allocated thrust/torque from actuator_motors; older name of BLF_OBS_ALLOC)'),
    '',
    '[bounds (paper)]',
    f'lp = ({g("BLF_LP_X")}, {g("BLF_LP_Y")}, {g("BLF_LP_Z")}) m',
    f'mv = ({g("BLF_MV_X")}, {g("BLF_MV_Y")}, {g("BLF_MV_Z")}) m/s',
    f'lT = ({g("BLF_LT_R")}, {g("BLF_LT_P")}, {g("BLF_LT_Y")}) rad',
    '',
    '[gains]',
    f'k     = ({g("BLF_K_X"):.4g}, {g("BLF_K_Y"):.4g}, {g("BLF_K_Z"):.4g})',
    f'sigma = ({g("BLF_SIG_X"):.4g}, {g("BLF_SIG_Y"):.4g}, {g("BLF_SIG_Z"):.4g})',
    f'kap   = ({g("BLF_KAP_R"):.4g}, {g("BLF_KAP_P"):.4g}, {g("BLF_KAP_Y"):.4g})',
    f'mu    = ({g("BLF_MU_R"):.4g}, {g("BLF_MU_P"):.4g}, {g("BLF_MU_Y"):.4g})',
    f'wf = {g("BLF_WF"):.4g} rad/s (roll, pitch), wf_yaw = {g("BLF_WF_YAW"):.4g} rad/s',
    f'command filter limits: vmax = {g("BLF_FLT_VMAX"):.4g} rad/s, amax = ({g("BLF_FLT_AMAX_RP"):.4g}, {g("BLF_FLT_AMAX_RP"):.4g}, {g("BLF_FLT_AMAX_Y"):.4g}) rad/s^2',
    f'eps_a = {g("BLF_EPS_A"):.4g} s, a = ({g("BLF_A1")}, {g("BLF_A2")}, {g("BLF_A3")})',
    f'eps_b = {g("BLF_EPS_B"):.4g} s, b = ({g("BLF_B1")}, {g("BLF_B2")}, {g("BLF_B3")})',
    '',
    '[saturations]',
    f'|Dv_hat|, |DU_hat| <= {g("BLF_DSAT")}; u_3 <= -{g("BLF_U3_MIN")} m/s^2; tilt <= {g("BLF_TILT_MAX"):.3g} deg; '
    f'T <= {g("BLF_T_MAX") if g("BLF_T_MAX") > 0 else g("BLF_FMAX"):.3f} N; vertical priority {int(g("BLF_SAT_VPRIO"))}; '
    f'position prediction between samples {int(g("BLF_PPRED"))}',
    '',
    '[scenario S1]',
    f'duration {g("BLF_S1_T")} s, braking {g("BLF_S1_BRK")} s, z offset {g("BLF_S1_ZOFF")} m (e_p(0) = (0, 0, 0.6))',
    'F_ext = m_x500 Dv_paper / 4.34 * BLF_DIST_SCALE, Dv_paper = (1.8 sin t, gust(t), 1.4 cos t) N',
    '  gust(t) = exp(-(t-3.51)^2/(2 0.4^2)) 40 cos r / sqrt(0.09^2 sin^2 r + cos^2 r), r = 3t + 3.15 pi',
    'tau_ext = J_x500 DU * BLF_DIST_SCALE, DU = (1.8 cos t, 0.5 sin t + 0.5, 2.3 sin t) rad/s^2',
    '',
]
os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out, 'w') as f:
    f.write('\n'.join(lines) + '\n')
print('\n'.join(lines))
