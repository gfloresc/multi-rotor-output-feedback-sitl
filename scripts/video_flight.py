#!/usr/bin/env python3
"""One flight of a video run (scripts/record_videos.sh) on SITL instance 1 (already started, video world):
takeoff, settle, one scenario, brake/hold, land; the ULog is copied to logs/video/<name>.ulg.

  scenario s1:           S1 helix with the synthetic disturbances at scale 1.0 (BLF_SCEN 1, BLF_DIST_SCALE 1.0)
  scenario hover_gusts:  hover with wind 6 m/s + 1-cosine gusts toward +y (BLF_SCEN 2, BLF_WIND_*)
  scenario helix_gusts:  S1 helix without synthetic disturbances, wind 6 m/s + gusts toward +y (BLF_SCEN 1)
  controller blf:        airframe 4061 (base: l_p1 = 0.15 m, k2 = 0.58, sigma2 = 1.37, BLF_SAFE_EXT 1), COMP 1, OF 1
  controller px4, px4t:  airframe 4062 with results/px4_tuned.json and MPC_Z_VEL_MAX_DN 3.0 (as run_S3.py)
  controller px4d:       airframe 4062, factory PX4 gains (none set), only MPC_Z_VEL_MAX_DN 3.0 (as run_S3.py)
  gust amplitude:        environment BLF_GAMP [m/s] (BLF_WIND_GAMP, default 3), mean wind BLF_WSPD [m/s] (default 6)

usage: video_flight.py <scenario> <controller> <name> [out_dir (default logs/video)]
"""
import os
import shutil
import sys
import time

import blf_flight as bf
import sitl_tune as st
from paths import ROOT

INST = 1
SETTLE = {'s1': 4.0, 'hover_gusts': 7.0, 'helix_gusts': 7.0}


def params(scenario, ctrl):
    p = {'BLF_CMD': 0}
    if ctrl == 'blf':
        p.update(BLF_COMP=1, BLF_OF=1)
    elif ctrl in ('px4', 'px4t'):
        p.update(st.gain_params(st.load_gains(os.path.join(ROOT, 'results', 'px4_tuned.json'))))
        p['MPC_Z_VEL_MAX_DN'] = 3.0
    elif ctrl == 'px4d':
        p['MPC_Z_VEL_MAX_DN'] = 3.0
    else:
        raise ValueError(ctrl)
    if scenario == 's1':
        p.update(BLF_SCEN=1, BLF_DIST_SCALE=1.0, BLF_WIND_EN=0)
    else:
        p.update(BLF_SCEN=2 if scenario == 'hover_gusts' else 1, BLF_DIST_SCALE=0.0, BLF_WIND_EN=1,
                 BLF_WIND_SPD=float(os.environ.get('BLF_WSPD', 6.0)), BLF_WIND_DIR=90.0, BLF_WIND_GUST=1,
                 BLF_WIND_GAMP=float(os.environ.get('BLF_GAMP', 3.0)), BLF_WIND_TC=1.0)
    return p


def main():
    scenario, ctrl, name = sys.argv[1:4]
    v = bf.Vehicle(f'udpin:127.0.0.1:{14540 + INST}')
    wait = (lambda s, cond=None: v.spin_sim(s, cond, wall_timeout=20 * s + 60))
    for k, val in params(scenario, ctrl).items():
        v.set_param(k, val)
    v.spin(60, lambda x: x.get_type() == 'SYS_STATUS' and
           x.onboard_control_sensors_health & bf.mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
    t_start = time.time()
    v.command(bf.mavutil.mavlink.MAV_CMD_DO_SET_MODE, bf.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, bf.PX4_MAIN_MODE_OFFBOARD)
    if v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) != 0:
        raise RuntimeError('arming failed')
    wait(8.0)
    wait(SETTLE[scenario])
    v.set_param('BLF_CMD', 1)
    print('scenario started', flush=True)
    wait(6.0 + 2.0 + 1.5)
    v.set_param('BLF_CMD', 0)
    v.set_param('BLF_WIND_SPD', 0.0)
    wait(3.0)
    v.set_param('BLF_CMD', 2)
    wait(60, lambda x: not v.armed)
    if v.armed:
        v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
        v.spin(2)
    time.sleep(2.0)
    log = bf.newest_log(t_start - 5, st.log_root(INST))
    dst = os.path.join(sys.argv[4] if len(sys.argv) > 4 else os.path.join(ROOT, 'logs', 'video'), f'{name}.ulg')
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(log, dst)
    v.m.close()
    print('ULog', dst, flush=True)


if __name__ == '__main__':
    main()
