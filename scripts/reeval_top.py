#!/usr/bin/env python3
"""Re-evaluate the best candidates of a SITL search with the candidate gains active during the whole flight
(takeoff, hover and scenarios; in the search they are switched in 1 s before each scenario from the baseline).

Selects the best candidate by the search cost (mean over repeats, worst scale) of the re-evaluation.

usage: reeval_top.py --log results/tuning/s2_px4_search.jsonl --top 10 --scales 1.0,0.3 [--param NAME=VALUE ...]
       --out results/tuning/s2_px4_reeval.json
"""
import argparse
import json
import os
import queue
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import blf_flight as bf
import sitl_tune as st
from paths import ROOT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', required=True)
    ap.add_argument('--top', type=int, default=10)
    ap.add_argument('--scales', default='1.0,0.3')
    ap.add_argument('--param', action='append', default=[])
    ap.add_argument('--instances', type=int, default=4)
    ap.add_argument('--speed', type=float, default=3.0)
    ap.add_argument('--tag', default='reeval')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    rows = [json.loads(line) for line in open(os.path.join(ROOT, a.log) if not os.path.isabs(a.log) else a.log)]
    rows = [r for r in rows if r.get('mode') == 'search']
    rows.sort(key=lambda r: r['J'])
    cands, seen = [], set()
    for r in rows:
        key = json.dumps(r['gains'], sort_keys=True)
        if key not in seen:
            seen.add(key)
            cands.append(r)
        if len(cands) >= a.top:
            break
    scales = [float(s) for s in a.scales.split(',')]
    extra = {k: bf.parse_value(v) for k, v in (kv.split('=') for kv in a.param)}
    insts = queue.Queue()
    for i in range(1, a.instances + 1):
        insts.put(i)

    class Args:
        pass
    args = Args()
    args.speed = a.speed

    def work(ci):
        g = cands[ci]['gains']
        inst = insts.get()
        try:
            segs, flown, armed = st.fly_batch([(g, s) for s in scales], args, g, f'{a.tag}_c{ci}', extra, inst)
        finally:
            insts.put(inst)
        ms = [segs[k] if k < len(segs) else dict(ok=0, J=1e3, reason='not flown') for k in range(len(scales))]
        J = max(st.cost(m) for m in ms)
        return ci, J, ms

    with ThreadPoolExecutor(max_workers=a.instances) as ex:
        res = list(ex.map(work, range(len(cands))))
    out = []
    for ci, J, ms in sorted(res, key=lambda x: x[1]):
        out.append(dict(search_J=cands[ci]['J'], search_it=cands[ci]['it'], J=J, gains=cands[ci]['gains'], m=ms))
        print(f"candidate {ci} (search it {cands[ci]['it']}, search J {cands[ci]['J']:.2f}): re-evaluated J {J:.2f} | "
              + ' | '.join(f"RMS {m.get('rms_ep', float('nan')) * 1e3:.0f} mm rmax {m.get('r_max', float('nan')):.2f}" for m in ms), flush=True)
    json.dump(dict(best=out[0], all=out), open(os.path.join(ROOT, a.out) if not os.path.isabs(a.out) else a.out, 'w'),
              indent=1, default=float)
    print('best re-evaluated J', out[0]['J'])


if __name__ == '__main__':
    main()
