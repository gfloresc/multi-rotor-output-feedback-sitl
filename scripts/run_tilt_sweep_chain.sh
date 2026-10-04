#!/usr/bin/env bash
# Tilt sweep (BLF_TILT_MAX 45 and 55 deg; 70 deg = the BLF_SAFE_EXT runs S1_tw35_safe1_* and S3ext) of the BLF paper
# with BLF_SAFE_EXT 1 and the same gains (results/final_gains_tw35.json with only 'tilt' changed):
# S1 at scales 1.0 and 0.3 (3 repeats) and the S3 helix with wind (3, 6, 9 m/s, 6 m/s + gusts; 3 repeats, one wind
# per flight).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
for tilt in 45 55; do
	for sc in 1.00 0.30; do
		BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/tilt_sweep/gains_tilt$tilt.json --scale $sc --reps 3 --variants 11 \
			--param BLF_TILT_MEASYAW=0 --param BLF_SAFE_EXT=1 --tag S1_tw35_tilt${tilt}_scale$sc
	done
	python3 run_S3.py --safe-ext 1 --ctrls 'BLF paper' --cases helix --single --reps 3 --param BLF_TILT_MAX=$tilt.0 --tag S3tilt$tilt
done
echo "TILT SWEEP DONE"
