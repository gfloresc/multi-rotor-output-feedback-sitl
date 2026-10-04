#!/usr/bin/env bash
# Protocol check of S1 (scale 1.0, BLF paper, l_p1 = 0.097 m, BLF_SAFE_EXT 1, 3 repeats): why the y offset of the
# one-scenario-per-flight runs with fixed seeds (lp sweep, base) is about twice that of the round-6 runs.
#   A: 3 scenarios in one flight on instance 1, Gazebo default seed (round-6 protocol)
#   B1: one scenario per flight, one flight at a time on instance 1, default seed
#   B: one scenario per flight, 3 flights in parallel (instances 1-3), default seed
#   C: one scenario per flight, 3 flights in parallel, fixed seeds (sweep/base protocol)
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
common=(--gains ../results/final_gains_tw35.json --scale 1.0 --variants 11 --param BLF_TILT_MEASYAW=0 --param BLF_SAFE_EXT=1 --param BLF_LP_X=0.097)
BLF_AIRFRAME=4061 python3 run_S1.py "${common[@]}" --reps 3 --batch 3 --tag S1_protoA
for k in 0 1 2; do
	BLF_AIRFRAME=4061 python3 run_S1.py "${common[@]}" --reps 1 --batch 1 --tag S1_protoB1_$k
done
BLF_AIRFRAME=4061 python3 run_S1.py "${common[@]}" --reps 3 --batch 1 --tag S1_protoB
BLF_AIRFRAME=4061 python3 run_S1.py "${common[@]}" --reps 3 --batch 1 --seed-base 40000 --tag S1_protoC
echo "PROTOCOL CHECK DONE"
