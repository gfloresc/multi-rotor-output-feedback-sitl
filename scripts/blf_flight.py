#!/usr/bin/env python3
"""Automated blf_control flight over MAVLink (PX4 SITL, airframe 4060_gz_x500_blf).

Procedure: set parameters -> Offboard mode -> arm (blf_control takes off with its own
reference) -> settle in hover -> optional step tests (BLF_CMD=3) -> optional scenario
(BLF_CMD=1, scenario clock t=0) for --duration s -> BLF_CMD=2 (blf_control lands) ->
disarm -> copy the ULog to logs/<name>.ulg (+ .json metadata).

No PX4 standard controller is involved at any stage.

Examples:
  blf_flight.py --name hover_test --duration 0
  blf_flight.py --name S1_comp_of --param BLF_COMP=1 --param BLF_OF=1 --duration 10
  blf_flight.py --name step_roll --duration 0 --step 0,0.3,0.1 --step 0,-0.3,0.1
"""
import argparse
import glob
import json
import os
import shutil
import struct
import sys
import time

from pymavlink import mavutil

from paths import PX4, ROOT  # noqa: E402
LOG_ROOT = f'{PX4}/build/px4_sitl_default/rootfs/log'
PX4_MAIN_MODE_OFFBOARD = 6


class Vehicle:
    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.m.wait_heartbeat(timeout=60)
        self.last_hb = 0.0
        self.armed = False
        self.custom_mode = 0
        self.z = float('nan')
        self.vz = float('nan')
        self.boot_ms = None   # vehicle time (= simulation time in SITL)
        self.statustexts = []

    def _gcs_heartbeat(self):
        if time.time() - self.last_hb > 0.5:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_hb = time.time()

    def spin(self, seconds, cond=None):
        t0 = time.time()
        while time.time() - t0 < seconds:
            self._gcs_heartbeat()
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if hasattr(msg, 'time_boot_ms') and msg.get_srcSystem() == self.m.target_system:
                self.boot_ms = msg.time_boot_ms
            if t == 'HEARTBEAT' and msg.get_srcSystem() == self.m.target_system and msg.get_srcComponent() == 1:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode
            elif t == 'LOCAL_POSITION_NED':
                self.z, self.vz = msg.z, msg.vz
            elif t == 'STATUSTEXT':
                print(f'  [px4] {msg.text}', flush=True)
                self.statustexts.append(msg.text)
            if cond is not None and cond(msg):
                return msg
        return None

    def spin_sim(self, seconds, cond=None, wall_timeout=None):
        """Like spin, but waits for `seconds` of vehicle (simulation) time."""
        while self.boot_ms is None:
            self.spin(0.1)
        t0 = self.boot_ms
        w0 = time.time()
        while self.boot_ms - t0 < seconds * 1000.0:
            if self.boot_ms < t0 - 1000:
                sys.exit('simulation time went backwards (world reset in Gazebo?): stopping')
            msg = self.spin(0.01, cond)
            if msg is not None:
                return msg
            if wall_timeout is not None and time.time() - w0 > wall_timeout:
                break
        return None

    def command(self, cmd, *params, timeout=5.0):
        p = list(params) + [0.0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)
        ack = self.spin(timeout, lambda x: x.get_type() == 'COMMAND_ACK' and x.command == cmd)
        return None if ack is None else ack.result

    def set_param(self, name, value, retries=5):
        is_int = isinstance(value, int)
        ptype = mavutil.mavlink.MAV_PARAM_TYPE_INT32 if is_int else mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        wire = struct.unpack('<f', struct.pack('<i', value))[0] if is_int else float(value)  # PX4: bytewise ints
        for _ in range(retries):
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), wire, ptype)
            msg = self.spin(2.0, lambda x: x.get_type() == 'PARAM_VALUE' and x.param_id == name)
            if msg is not None:
                if is_int:
                    ok = struct.unpack('<i', struct.pack('<f', msg.param_value))[0] == value
                else:
                    ok = abs(msg.param_value - value) <= 1e-6 * max(1.0, abs(value))
                if ok:
                    return True
        raise RuntimeError(f'could not set {name}={value}')


def parse_value(s):
    try:
        return int(s)
    except ValueError:
        return float(s)


def newest_log(after, log_root=None):
    logs = [f for f in glob.glob(f'{log_root or LOG_ROOT}/*/*.ulg') if os.path.getmtime(f) >= after]
    return max(logs, key=os.path.getmtime) if logs else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', required=True, help='run name (ULog copied to logs/<name>.ulg)')
    ap.add_argument('--param', action='append', default=[], help='NAME=VALUE, set before arming')
    ap.add_argument('--settle', type=float, default=5.0, help='hover time after the takeoff [s]')
    ap.add_argument('--step', action='append', default=[],
                    help='step test AXIS,AMP,T (BLF_STEP_AX/AMP/T; doublet +A, -A), repeatable, run in hover')
    ap.add_argument('--step-gap', type=float, default=3.0, help='hover time after each step test [s]')
    ap.add_argument('--duration', type=float, default=12.0, help='scenario duration [s] (0: no scenario)')
    ap.add_argument('--after', type=float, default=2.0, help='hover time after the scenario [s]')
    ap.add_argument('--speed', type=float, default=1.0, help='simulation speed factor (SIM_SPEED of sitl.sh)')
    ap.add_argument('--url', default='')
    ap.add_argument('--inst', type=int, default=-1, help='SITL instance of sitl_multi.sh (-1: sitl.sh instance 0)')
    ap.add_argument('--outdir', default=os.path.join(ROOT, 'logs'))
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)
    port = 14540 + max(args.inst, 0)
    v = Vehicle(args.url or f'udpin:127.0.0.1:{port}')
    log_root = f'{PX4}/build/px4_sitl_default/rootfs/inst{args.inst}/log' if args.inst >= 0 else LOG_ROOT
    print(f'connected to system {v.m.target_system}', flush=True)

    params = {'BLF_CMD': 0}
    for kv in args.param:
        k, val = kv.split('=')
        params[k] = parse_value(val)
    for k, val in params.items():
        v.set_param(k, val)
        print(f'  {k} = {val}', flush=True)

    ok = v.spin(90, lambda x: x.get_type() == 'SYS_STATUS' and
                x.onboard_control_sensors_health & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
    print('pre-arm checks ok' if ok else 'WARNING: pre-arm flag not seen', flush=True)

    t_start = time.time()
    res = v.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    PX4_MAIN_MODE_OFFBOARD)
    print(f'offboard mode: result {res}', flush=True)
    res = v.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    print(f'arm: result {res}', flush=True)
    if res != 0:
        sys.exit('arming failed')

    # all waits in vehicle (simulation) time
    wait = (lambda s, cond=None: v.spin_sim(s, cond, wall_timeout=20 * s / args.speed + 60))
    tko_t = float(params.get('BLF_TKO_T', 5.0))
    wait(tko_t + args.settle)
    print(f'hover: z = {v.z:.3f} m, vz = {v.vz:.3f} m/s', flush=True)
    if not v.armed:
        sys.exit('vehicle disarmed during takeoff')

    for st in args.step:
        ax, amp, T = st.split(',')
        v.set_param('BLF_STEP_AX', int(ax))
        v.set_param('BLF_STEP_AMP', float(amp))
        v.set_param('BLF_STEP_T', float(T))
        v.set_param('BLF_CMD', 3)
        print(f'step test axis {ax} amplitude {amp} ({T} s)', flush=True)
        wait(2 * float(T) + args.step_gap)

    if args.duration > 0:
        v.set_param('BLF_CMD', 1)
        print('scenario started', flush=True)
        wait(args.duration)
        v.set_param('BLF_CMD', 0)
        print(f'scenario done: z = {v.z:.3f} m', flush=True)
        wait(args.after)

    v.set_param('BLF_CMD', 2)
    print('landing', flush=True)
    wait(60, lambda x: not v.armed)
    if v.armed:
        print('not disarmed automatically: forcing disarm', flush=True)
        v.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
        v.spin(3)
    print(f'disarmed: {not v.armed}', flush=True)

    time.sleep(2.0)  # let the logger close the file
    log = newest_log(t_start - 5, log_root)
    if log is None:
        sys.exit('no ULog found')
    dst = os.path.join(args.outdir, f'{args.name}.ulg')
    shutil.copy2(log, dst)
    meta = dict(name=args.name, params=params, settle=args.settle, steps=args.step, duration=args.duration,
                speed=args.speed, source_log=os.path.relpath(log, PX4), statustexts=v.statustexts)
    with open(os.path.join(args.outdir, f'{args.name}.json'), 'w') as f:
        json.dump(meta, f, indent=2)
    print(f'ULog: {dst}', flush=True)


if __name__ == '__main__':
    main()
