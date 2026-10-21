#!/usr/bin/env bash
# Campaign of the journal version: blf_control with the xi-barrier law (airframe 4063, gains
# results/xi_tune/xi_tune_SB_best_gains.json) against the PX4 cascade (airframe 4062, tuned and factory gains).
#   S1 (BLF paper, BLF COMP=0) and S2 (PX4 tuned, PX4 default) at scales 1.0 and 0.3;
#   S3 hover and helix with the base wind profiles and with the gust sweep (all four controllers);
# 3 repeats, one scenario per flight, one simulation seed per flight (first seed SEED0, default 100000).
# Before every batch the script waits until no other heavy job runs (SITL at 3x degrades under CPU starvation).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
GAINS=${GAINS:-../results/xi_tune/xi_tune_SB_best_gains.json}; SUF=${SUF:-J}; SEED0=${SEED0:-100000}; AF=${AF:-4063}; BLF_ONLY=${BLF_ONLY:-0}   # BLF_ONLY=1: only the BLF rows (another BLF configuration)
idle() { [ "$(ps -eo pcpu,args | awk '$1 > 50 && /python/ && !/run_S|sitl_tune|awk/' | wc -l)" -eq 0 ] &&
	awk '{exit !($1 < 8)}' /proc/loadavg; }
wait_idle() { until idle; do sleep 60; done; echo "$(date '+%F %T') load $(cut -d' ' -f1 /proc/loadavg): $1"; }
for sc in 1.00 0.30; do
	[ "$sc" = 1.00 ] && o=0 || o=100
	wait_idle "S1 $sc"
	BLF_AIRFRAME=$AF python3 run_S1.py --gains $GAINS --scale $sc --reps 3 --variants 11,01 --batch 1 \
		--seed-base $((SEED0 + o)) --tag S1_${SUF}_scale$sc
	wait_idle "S2 tuned $sc"
	[ "$BLF_ONLY" = 1 ] || BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_tuned.json --scale $sc --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --seed-base $((SEED0 + 1000 + o)) --tag S2_${SUF}_px4_tuned_scale$sc
	wait_idle "S2 default $sc"
	[ "$BLF_ONLY" = 1 ] || BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale $sc --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 default" --seed-base $((SEED0 + 1500 + o)) --tag S2_${SUF}_px4_default_scale$sc
done
wait_idle "S3 base winds"
python3 run_S3.py --blf-airframe $AF --single --reps 3 --seed-base $((SEED0 + 2000)) --tag S3$SUF
wait_idle "S3 gust sweep"
python3 run_S3.py --blf-airframe $AF --single --reps 3 --winds '6 m/s + gusts +-3;6 m/s + gusts +-6;6 m/s + gusts +-9;9 m/s + gusts +-6' \
	--seed-base $((SEED0 + 3000)) --tag S3${SUF}gust
echo "JOURNAL CAMPAIGN DONE $(date '+%F %T')"
