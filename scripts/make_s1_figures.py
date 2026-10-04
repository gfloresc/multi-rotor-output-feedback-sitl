#!/usr/bin/env python3
"""Figures and metrics of the median run of every S1 variant (results/S1_scale*_summary.json)."""
import json, os, subprocess, sys
import numpy as np
from paths import ROOT

for f in sys.argv[1:]:
    S = json.load(open(f))
    runs = []
    for v in S['variants']:
        ms = [m for m in v['metrics'] if 'log' in m]
        if not ms:
            continue
        rms = np.array([m.get('rms_ep', np.inf) for m in ms])
        k = int(np.argsort(rms)[len(rms) // 2])          # median repeat
        m = ms[k]
        label = v['label'].replace(',', '').replace('=', '').replace('(', '').replace(')', '').replace(' ', '_')
        runs.append(f"{label}={os.path.join(ROOT, m['log'])}@{m['seg']}")
    cmd = [sys.executable, os.path.join(ROOT, 'scripts', 'postprocess.py'), '--tag', S['tag'], '--out', os.path.join(ROOT, 'results')]
    for r in runs:
        cmd += ['--run', r]
    subprocess.run(cmd, check=True)
