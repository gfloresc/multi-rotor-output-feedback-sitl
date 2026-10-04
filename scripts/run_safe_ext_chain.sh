#!/usr/bin/env bash
# BLF_SAFE_EXT: S1 of the BLF paper at scales 1.0 and 0.3 (3 repeats) with the extension and, in the same session,
# without it (paper law); then the S3 helix with wind of the BLF paper and BLF COMP=0 with the extension
# (3 repeats, one wind profile per flight). Same gains (results/final_gains_tw35.json), no retuning.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
for ext in 1 0; do
	for sc in 1.00 0.30; do
		BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/final_gains_tw35.json --scale $sc --reps 3 --variants 11 \
			--param BLF_TILT_MEASYAW=0 --param BLF_SAFE_EXT=$ext --tag S1_tw35_safe${ext}_scale$sc
	done
done
python3 run_S3.py --safe-ext 1 --ctrls 'BLF paper,BLF COMP=0' --cases helix --single --reps 3 --tag S3ext
