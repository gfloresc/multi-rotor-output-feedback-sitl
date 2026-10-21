#!/usr/bin/env bash
# Three more repeats of S1/S2 of the journal campaign (run_journal_campaign.sh) at scales 1.0 and 0.3 for every
# controller, with new seeds (SEED0 + 50 / 1050 / 1550 + 0 or 100): tags S1_J_scale*_b, S2_J_*_scale*_b.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
GAINS=${GAINS:-../results/xi_tune/xi_tune_SB_best_gains.json}; SUF=${SUF:-J}; SEED0=${SEED0:-100000}; AF=${AF:-4063}; BLF_ONLY=${BLF_ONLY:-0}   # BLF_ONLY=1: only the BLF rows (another BLF configuration)
for sc in 1.00 0.30; do
	[ "$sc" = 1.00 ] && o=0 || o=100
	BLF_AIRFRAME=$AF python3 run_S1.py --gains $GAINS --scale $sc --reps 3 --variants 11,01 --batch 1 \
		--seed-base $((SEED0 + 50 + o)) --tag S1_${SUF}_scale${sc}_b
	[ "$BLF_ONLY" = 1 ] || BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_tuned.json --scale $sc --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 tuned" --seed-base $((SEED0 + 1050 + o)) --tag S2_${SUF}_px4_tuned_scale${sc}_b
	[ "$BLF_ONLY" = 1 ] || BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale $sc --reps 3 --variants 11 --batch 1 \
		--param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 default" --seed-base $((SEED0 + 1550 + o)) --tag S2_${SUF}_px4_default_scale${sc}_b
done
echo "JOURNAL S1 MORE DONE"
