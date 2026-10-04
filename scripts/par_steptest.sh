#!/usr/bin/env bash
# step tests on N parallel instances at speed S: fidelity of the loop timing under load
N=${1:-6}; SP=${2:-3}
for i in $(seq 1 $N); do (SIM_SPEED=$SP ./sitl_multi.sh start $i > /dev/null) & done; wait
for i in $(seq 1 $N); do
  (python3 - <<PY
import sys; sys.argv=['x']
import blf_flight as bf, time, os, shutil
v = bf.Vehicle('udpin:127.0.0.1:$((14540+i))')
for k, val in {'BLF_CMD': 0}.items(): v.set_param(k, val)
v.spin(60, lambda x: x.get_type()=='SYS_STATUS' and x.onboard_control_sensors_health & bf.mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
t0 = time.time()
v.command(bf.mavutil.mavlink.MAV_CMD_DO_SET_MODE, bf.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)
v.command(bf.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
w = lambda s, c=None: v.spin_sim(s, c, wall_timeout=60)
w(8)
for ax, amp, T in [(1, 0.3, 0.1), (3, 3.0, 0.15)]:
    v.set_param('BLF_STEP_AX', ax); v.set_param('BLF_STEP_AMP', amp); v.set_param('BLF_STEP_T', T); v.set_param('BLF_CMD', 3); w(2*T + 2)
v.set_param('BLF_CMD', 2); w(40, lambda x: not v.armed); time.sleep(2)
from paths import PX4
log = bf.newest_log(t0 - 5, f'{PX4}/build/px4_sitl_default/rootfs/inst$i/log')
shutil.copy2(log, '../logs/par_step_$i.ulg')
PY
  ) &
done; wait
for i in $(seq 1 $N); do echo "instance $i:"; PYTHONPATH=../.pydeps python3 identify_motor.py ../logs/par_step_$i.ulg --steps; done
./sitl_multi.sh stopall > /dev/null
