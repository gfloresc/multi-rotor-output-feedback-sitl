#!/usr/bin/env bash
# Robustness check of the xi law (airframe 4063) for the light vehicle: S1 at scale 1.0 (BLF paper) and the helix with
# 6 m/s + gusts of +-9 m/s, 3 runs each, on the vehicles of mass x0.8 and nominal, with the seeds of the model-error
# test (S1 81000, helix 80003 = the BLF helix jobs of run_model_error.sh).
#   run_m080_check.sh <tag> <gains json> [--param NAME=VALUE ...]   (params also applied to the helix flights)
# Fly with the host free of other heavy jobs (scripts/other_cpu.py: cores used by other processes); the runs of
# results/M8_* were re-flown whenever other jobs took more than 6 cores during a batch.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
TAG=$1; G=$2; shift 2
for c in m080 nominal; do
	if [ "$c" = nominal ]; then export BLF_SIM_MODEL=gz_x500_blf_tw35; else export BLF_SIM_MODEL=gz_x500_blf_tw35_$c; fi
	BLF_AIRFRAME=4063 python3 run_S1.py --gains $G --scale 1.0 --reps 3 --variants 11 --batch 1 --instances 3 "$@" \
		--seed-base 81000 --tag M8_${TAG}_${c}_S1
	GP=$(BLF_AIRFRAME=4063 python3 -c "import json,sitl_tune as st;print(' '.join(f'--param {k}={v}' for k,v in st.gain_params(json.load(open('$G'))).items()))")
	python3 run_S3.py --blf-airframe 4063 --ctrls 'BLF paper' --cases helix --winds '6 m/s + gusts +-9' --reps 3 --single --instances 3 \
		$GP "$@" --seed-base 80003 --tag M8_${TAG}_${c}_S3
done
