#!/usr/bin/env bash
# S2 campaign (PX4 cascade, airframe 4062) and the BLF reference runs, sequentially on 4 SITL instances.
set -e
cd "$(dirname "$0")"
source ./paths.sh
export PYTHONPATH=$ROOT/.pydeps
# 1. PX4 factory tuning
BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale 1.0 --reps 3 --variants 11 --label "PX4 factory" --tag S2_px4_factory_scale1.00
BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale 0.3 --reps 3 --variants 11 --label "PX4 factory" --tag S2_px4_factory_scale0.30
# 2. BLF with the paper allocation (BLF_TILT_MEASYAW 0), current firmware: paper and COMP=0
BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/final_gains_tw35.json --scale 1.0 --reps 3 --variants 11,01 --param BLF_TILT_MEASYAW=0 --tag S1_tw35_final_scale1.00
BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/final_gains_tw35.json --scale 0.3 --reps 3 --variants 11,01 --param BLF_TILT_MEASYAW=0 --tag S1_tw35_final_scale0.30
# 3. fair PX4 gain search: same cost and aggregation as the BLF SITL searches (mean over repeats, worst scale)
BLF_AIRFRAME=4062 python3 sitl_tune.py search --x0 ../results/px4_x0.json --baseline ../results/px4_factory.json \
	--scales 1.0,0.3 --reps 1 --iters 20 --popsize 12 --sigma0 0.3 --batch 8 --speed 3 --instances 4 --seed 7 \
	--param MPC_Z_VEL_MAX_DN=3.0 --tag s2_px4_search
# 4. PX4 tuned
BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/tuning/s2_px4_search_best.json --scale 1.0 --reps 3 --variants 11 --param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --tag S2_px4_tuned_scale1.00
BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/tuning/s2_px4_search_best.json --scale 0.3 --reps 3 --variants 11 --param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --tag S2_px4_tuned_scale0.30
echo "S2 chain done"
