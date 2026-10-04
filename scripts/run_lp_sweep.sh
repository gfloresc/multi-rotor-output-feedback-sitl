#!/usr/bin/env bash
# Sweep of BLF_LP_X (70 deg, BLF_SAFE_EXT 1, same gains) of the BLF paper in the scenarios that fail most: S1 at scales
# 1.0 and 0.3 and the S3 helix at 6 m/s and 6 m/s + gusts, 3 repeats, one scenario per flight, one simulation seed per
# flight (seed bases 10000 + 100 i for S1, 20000 + 100 i for S3; value i of the list).
#   run_lp_sweep.sh [tag-prefix S1 tag-prefix S3 seed-offset]   (validation: run_lp_sweep.sh with LP_VALUES=... and
#                                                                   SEED_OFFSET=5000, TAG=lpval)
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
VALUES=${LP_VALUES:-"0.10 0.12 0.15 0.18 0.20 0.25"}
TAG=${TAG:-lpsweep}
OFF=${SEED_OFFSET:-0}
i=0
for v in $VALUES; do
	for sc in 1.00 0.30; do
		[ "$sc" = 1.00 ] && sb=$((10000 + OFF + 100 * i)) || sb=$((10010 + OFF + 100 * i))
		BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/final_gains_tw35.json --scale $sc --reps 3 --variants 11 --batch 1 \
			--param BLF_TILT_MEASYAW=0 --param BLF_SAFE_EXT=1 --param BLF_LP_X=$v --seed-base $sb --tag S1_${TAG}_${v}_scale$sc
	done
	python3 run_S3.py --safe-ext 1 --ctrls 'BLF paper' --cases helix --single --reps 3 --winds '6 m/s;6 m/s + gusts' \
		--param BLF_LP_X=$v --seed-base $((20000 + OFF + 100 * i)) --tag S3${TAG}_$v
	i=$((i + 1))
done
echo "LP SWEEP DONE"
