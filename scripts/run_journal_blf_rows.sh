#!/usr/bin/env bash
# BLF rows of the journal campaign after a change of the BLF configuration (airframe AF, gains GAINS), 6 runs per cell:
#   S1 at scales 1.0 and 0.3 (BLF paper, BLF COMP=0; seeds of run_journal_campaign.sh and run_journal_s1_more.sh):
#   tags S1_${SUF}_scale*, S1_${SUF}_scale*_b;
#   model-error test, BLF rows only (S3 hover and helix with 6 m/s + gusts of +-9 m/s, S1 scale 1.0): tags ${MEPFX}_*;
#   (PARTS s3) S3 base winds and gust sweep of run_journal_campaign.sh, BLF paper and BLF COMP=0 only (first in the job
#   order of run_S3.py, so same seeds; the PX4 rows stay those of S3J, S3Jgust): tags S3${SUF}, S3${SUF}gust.
# Every batch runs through sitl_guard.sh (host free of other heavy jobs); SKIP_DONE=1 skips the S1 batches already flown.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source ./sitl_guard.sh
GAINS=${GAINS:-../results/xi_tune/xi_final_gains.json}; AF=${AF:-4063}; SUF=${SUF:-J2}; MEPFX=${MEPFX:-MEJ2}; SEED0=${SEED0:-100000}
R=../results
PARTS=${PARTS:-"s1 me"}   # s1: S1 rows, me: model-error rows, s3: S3 rows
[[ " $PARTS " == *" s1 "* ]] && for sc in 1.00 0.30; do
	[ "$sc" = 1.00 ] && o=0 || o=100
	for part in a b; do
		[ $part = a ] && s=$((SEED0 + o)) && t=S1_${SUF}_scale$sc || { s=$((SEED0 + 50 + o)); t=S1_${SUF}_scale${sc}_b; }
		[ -n "$SKIP_DONE" ] && [ -f "$R/${t}_summary.json" ] && continue
		guarded "$R/${t}_summary.json" env BLF_AIRFRAME=$AF python3 run_S1.py --gains $GAINS --scale $sc --reps 3 --variants 11,01 \
			--batch 1 --seed-base $s --tag $t
	done
done
[[ " $PARTS " == *" me "* ]] && for c in nominal m080 m130 j080 j120 m130j120; do
	if [ "$c" = nominal ]; then export BLF_SIM_MODEL=gz_x500_blf_tw35; else export BLF_SIM_MODEL=gz_x500_blf_tw35_$c; fi
	guarded "$R/${MEPFX}_${c}_S3_runs.json" python3 run_S3.py --blf-airframe $AF --ctrls 'BLF paper,BLF COMP=0' --single --reps 6 \
		--winds '6 m/s + gusts +-9' --seed-base 80000 --tag ${MEPFX}_${c}_S3
	guarded "$R/${MEPFX}_${c}_S1_blf_summary.json" env BLF_AIRFRAME=$AF python3 run_S1.py --gains $GAINS --scale 1.0 --reps 6 \
		--variants 11,01 --batch 1 --param BLF_TILT_MEASYAW=0 --seed-base 81000 --tag ${MEPFX}_${c}_S1_blf
done
unset BLF_SIM_MODEL
[[ " $PARTS " == *" s3 "* ]] && {
	guarded "$R/S3${SUF}_runs.json" python3 run_S3.py --blf-airframe $AF --ctrls 'BLF paper,BLF COMP=0' --single --reps 3 \
		--seed-base $((SEED0 + 2000)) --tag S3$SUF
	guarded "$R/S3${SUF}gust_runs.json" python3 run_S3.py --blf-airframe $AF --ctrls 'BLF paper,BLF COMP=0' --single --reps 3 \
		--winds '6 m/s + gusts +-3;6 m/s + gusts +-6;6 m/s + gusts +-9;9 m/s + gusts +-6' --seed-base $((SEED0 + 3000)) --tag S3${SUF}gust
}
echo "JOURNAL BLF ROWS DONE"
