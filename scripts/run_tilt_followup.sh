#!/usr/bin/env bash
# Follow-up of the tilt sweep: S1 repeats that started after a loss of control in the same flight are re-flown, one
# scenario per flight (<tag>_refly); with LP02=1, the diagnostic helix with wind with l_p1 = 0.2 m (base configuration
# otherwise: BLF_TILT_MAX 70, BLF_SAFE_EXT 1), BLF paper, 3 repeats.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
python3 - <<'PY' > ../logs/tilt_refly_list.txt
import json, os
from run_S3 import pre_start_lost
from paths import ROOT
for tilt in (45, 55):
    for sc in ('1.00', '0.30'):
        tag = f'S1_tw35_tilt{tilt}_scale{sc}'
        p = os.path.join(ROOT, 'results', f'{tag}_summary.json')
        if not os.path.exists(p):
            continue
        ms = json.load(open(p))['variants'][0]['metrics']
        n = sum(1 for m in ms if m['seg'] > 0 and pre_start_lost(os.path.join(ROOT, m['log']), m['seg']))
        if n:
            print(tilt, sc, n, tag)
PY
while read -r tilt sc n tag; do
	BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/tilt_sweep/gains_tilt$tilt.json --scale $sc --reps "$n" --batch 1 \
		--variants 11 --param BLF_TILT_MEASYAW=0 --param BLF_SAFE_EXT=1 --tag ${tag}_refly
done < ../logs/tilt_refly_list.txt
if [ "${LP02:-0}" = 1 ]; then
	python3 run_S3.py --safe-ext 1 --ctrls 'BLF paper' --cases helix --single --reps 3 --param BLF_LP_X=0.2 --tag S3lp02
fi
echo "FOLLOWUP DONE"
