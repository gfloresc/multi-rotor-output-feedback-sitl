#!/usr/bin/env bash
# Short retune of the y loop (BLF_K_Y, BLF_SIG_Y; other gains fixed) with the base configuration (l_p1 = 0.15 m, 70 deg,
# BLF_SAFE_EXT 1): BLF paper in S1 at scales 1.0 and 0.3 and the S3 helix at 6 m/s + gusts, one scenario per flight,
# one seed per flight.  CANDS="k2:s2 ..." REPS=1|3 TAG=... SEED0=... run_y_retune.sh
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
REPS=${REPS:-1}; TAG=${TAG:-yscr}; SEED0=${SEED0:-50000}
i=0
for c in $CANDS; do
	k=${c%%:*}; s=${c##*:}
	G=../results/y_retune/gains_k${k}_s${s}.json
	for sc in 1.00 0.30; do
		[ "$sc" = 1.00 ] && o=0 || o=20
		BLF_AIRFRAME=4061 python3 run_S1.py --gains $G --scale $sc --reps $REPS --variants 11 --batch 1 --param BLF_TILT_MEASYAW=0 \
			--seed-base $((SEED0 + 100 * i + o)) --tag S1_${TAG}_k${k}_s${s}_scale$sc
	done
	python3 run_S3.py --ctrls 'BLF paper' --cases helix --single --reps $REPS --winds '6 m/s + gusts' \
		--param BLF_K_Y=$k --param BLF_SIG_Y=$s --seed-base $((SEED0 + 100 * i + 40)) --tag S3${TAG}_k${k}_s${s}
	i=$((i + 1))
done
echo "Y RETUNE DONE"
