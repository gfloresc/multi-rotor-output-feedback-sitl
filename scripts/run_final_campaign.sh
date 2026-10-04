#!/usr/bin/env bash
# Base configuration with the chosen l_p1 (airframe 4061 default BLF_LP_X; 4062 sources 4061): S1 (BLF paper, BLF COMP=0),
# S2 (PX4 tuned), S3 (hover and helix with wind, BLF paper, BLF COMP=0, PX4 tuned), 3 repeats, one scenario per flight,
# one simulation seed per flight (bases 30000 S1, 31000 S2, 32000 S3; distinct from the sweep and the validation).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
# GAINS: BLF gains JSON (S1); SUF: tag suffix (S1_base$SUF_*, S2_base$SUF_*, S3base$SUF); SEED0: first seed (30000)
GAINS=${GAINS:-../results/final_gains_tw35.json}; SUF=${SUF:-}; SEED0=${SEED0:-30000}
for sc in 1.00 0.30; do
	[ "$sc" = 1.00 ] && o=0 || o=100
	BLF_AIRFRAME=4061 python3 run_S1.py --gains $GAINS --scale $sc --reps 3 --variants 11,01 --batch 1 \
		--param BLF_TILT_MEASYAW=0 --seed-base $((SEED0 + o)) --tag S1_base${SUF}_scale$sc
	BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_tuned.json --scale $sc --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --seed-base $((SEED0 + 1000 + o)) --tag S2_base${SUF}_px4_tuned_scale$sc
done
python3 run_S3.py --single --reps 3 --seed-base $((SEED0 + 2000)) --tag S3base$SUF
echo "FINAL CAMPAIGN DONE"
