#!/usr/bin/env bash
# Model-error test: the VEHICLE in Gazebo changes (scripts/make_model_variants.py), every controller keeps its nominal
# parameters (BLF: base configuration v2, nominal m and J in the law and the observers; PX4 default and tuned as in the
# campaign, MPC_THR_HOVER included). Per vehicle case: hover and helix with 6 m/s + gusts of +-9 m/s (4 controllers,
# run_S3.py) and S1 at scale 1.0 (BLF paper and COMP=0, PX4 default, PX4 tuned, run_S1.py); 3 repeats, one scenario
# per flight. Paired seeds: the same seed bases for every vehicle case.
#   run_model_error.sh [cases]     (default: nominal m080 m130 j080 j120 m130j120)
#   AF=4063 GAINS=<json> PFX=MEJ BLF_ONLY=1 run_model_error.sh: only the BLF rows with another airframe (journal
#   version: xi-barrier law), same seeds as the PX4 rows of the default run
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
CASES=${*:-nominal m080 m130 j080 j120 m130j120}
AF=${AF:-4061}; GAINS=${GAINS:-../results/final_gains_tw35_v2.json}; PFX=${PFX:-ME}; BLF_ONLY=${BLF_ONLY:-0}
if [ "$BLF_ONLY" = 1 ]; then S3C=(--ctrls 'BLF paper,BLF COMP=0'); else S3C=(); fi
for c in $CASES; do
	if [ "$c" = nominal ]; then export BLF_SIM_MODEL=gz_x500_blf_tw35; else export BLF_SIM_MODEL=gz_x500_blf_tw35_$c; fi
	echo "=== vehicle case $c ($BLF_SIM_MODEL)"
	python3 run_S3.py --blf-airframe $AF "${S3C[@]}" --single --reps 3 --winds '6 m/s + gusts +-9' --seed-base 80000 --tag ${PFX}_${c}_S3
	BLF_AIRFRAME=$AF python3 run_S1.py --gains $GAINS --scale 1.0 --reps 3 --variants 11,01 --batch 1 \
		--param BLF_TILT_MEASYAW=0 --seed-base 81000 --tag ${PFX}_${c}_S1_blf
	[ "$BLF_ONLY" = 1 ] && continue
	BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale 1.0 --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 default" --seed-base 81100 --tag ME_${c}_S1_px4_default
	BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_tuned.json --scale 1.0 --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --seed-base 81200 --tag ME_${c}_S1_px4_tuned
done
echo "MODEL ERROR DONE"
