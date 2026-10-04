#!/usr/bin/env python3
"""Side-by-side comparison video of one scenario: Proposed (BLF) | PX4 (tuned) (ffmpeg: concat + hstack + ASS + H.264).

usage: compose_video.py <s1|hover_gusts|helix_gusts>

Inputs (record_videos.sh): logs/video/<scenario>_<ctrl>.ulg and logs/video/frames_<scenario>_<ctrl>/, ctrl = blf, px4.
Output: results/videos/<scenario>_comparison.mp4 (1920x1080, 30 fps, H.264), scenario time -1 s to 8.5 s.
Synchronization: camera frames carry the simulation time and PX4 runs on the simulation clock; the scenario start of
each run is read from its ULog (first blf_debug sample with t_scen >= 0). For each output frame the camera frame with
the nearest simulation time is used. Overlays: controller and scenario label on each side, scenario time, current
position error ||e_p|| of each side (blf_debug), title card during the first 2.5 s.
"""
import csv
import os
import subprocess
import sys

import imageio_ffmpeg
import numpy as np

from paths import ROOT
from ulog_tools import load, vec

LOGS = f'{ROOT}/logs/video'
OUT = f'{ROOT}/results/videos'
FPS = 30
COL_W, H = 960, 1080
T0, T1 = -1.0, 8.5
CASES = [('blf', 'Proposed (BLF)'), ('px4', 'PX4 (tuned)')]
SCEN = {
    's1': dict(label='S1: helix + synthetic disturbances (scale 1.0)',
               title='S1 - Helix with synthetic force/torque disturbances (scale 1.0)'),
    'hover_gusts': dict(label='Hover, wind 6 m/s + gusts',
                        title='S3 - Hover under wind 6 m/s with 1-cosine gusts (toward +y)'),
    'helix_gusts': dict(label='Helix, wind 6 m/s + gusts',
                        title='S3 - Helix under wind 6 m/s with 1-cosine gusts (toward +y)'),
}
SUB = ('x500 (T/W 3.5), PX4 SITL + Gazebo. Green sphere/dots: position reference.\\N'
       'Orange dots: vehicle trail (last 6 s). Scenario starts at t = 0 s.')
FONTS = '/usr/share/fonts/truetype/dejavu'


def ass_time(t):
    t = max(t, 0.0)
    return f'{int(t // 3600)}:{int(t % 3600 // 60):02d}:{t % 60:05.2f}'


def main():
    S = sys.argv[1]
    cfg = SCEN[S]
    n = int(round((T1 - T0) * FPS))
    tv = T0 + np.arange(n) / FPS                      # scenario time of every output frame
    work = f'{LOGS}/compose_{S}'
    os.makedirs(work, exist_ok=True)
    os.makedirs(OUT, exist_ok=True)
    inputs, errors = [], []
    for case, _ in CASES:
        d = load(f'{LOGS}/{S}_{case}.ulg', ['blf_debug'])['blf_debug']
        i0 = int(np.argmax(d['t_scen'] >= 0))
        t_start = d['timestamp_sample'][i0] * 1e-6 - d['t_scen'][i0]       # simulation time of t_scen = 0
        with open(f'{LOGS}/frames_{S}_{case}/frames.csv') as f:
            rows = list(csv.DictReader(f))
        files = [r['file'] for r in rows]
        ts = np.array([float(r['sim_time_s']) for r in rows])
        grid = t_start + tv
        idx = np.clip(np.searchsorted(ts, grid), 1, len(ts) - 1)
        idx = np.where(np.abs(ts[idx - 1] - grid) <= np.abs(ts[idx] - grid), idx - 1, idx)
        gap = np.abs(ts[idx] - grid).max()
        if gap > 1.5 / FPS:
            print(f'warning: {S} {case}: nearest camera frame up to {gap * 1e3:.0f} ms away')
        lst = f'{work}/{case}.txt'
        with open(lst, 'w') as f:
            for k in idx:
                f.write(f"file '{LOGS}/frames_{S}_{case}/{files[k]}'\nduration {1.0 / FPS:.6f}\n")
            f.write(f"file '{LOGS}/frames_{S}_{case}/{files[idx[-1]]}'\n")
        inputs.append(lst)
        tb = d['timestamp_sample'] * 1e-6 - t_start
        err = np.linalg.norm(vec(d, 'e_p'), axis=1)
        errors.append(np.interp(tv, tb, err))
        print(f'{S} {case}: scenario start at sim time {t_start:.3f} s, {len(rows)} frames, max ||e_p|| in [0, 6] s = '
              f'{err[(tb >= 0) & (tb <= 6)].max():.3f} m')

    W = COL_W * len(CASES)
    ass = ['[Script Info]', 'ScriptType: v4.00+', f'PlayResX: {W}', f'PlayResY: {H}', 'WrapStyle: 2', '', '[V4+ Styles]',
           'Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, '
           'Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding',
           'Style: Label,DejaVu Sans,40,&H00FFFFFF,&H00FFFFFF,&H00000000,&H90000000,1,0,0,0,100,100,0,0,3,10,0,8,10,10,24,1',
           'Style: Scen,DejaVu Sans,28,&H00FFFFFF,&H00FFFFFF,&H00000000,&H90000000,0,0,0,0,100,100,0,0,3,8,0,8,10,10,24,1',
           'Style: Err,DejaVu Sans Mono,34,&H00FFFFFF,&H00FFFFFF,&H00000000,&H90000000,1,0,0,0,100,100,0,0,3,10,0,2,10,10,90,1',
           'Style: Time,DejaVu Sans Mono,38,&H00FFFFFF,&H00FFFFFF,&H00000000,&H90000000,1,0,0,0,100,100,0,0,3,10,0,2,10,10,24,1',
           'Style: Title,DejaVu Sans,52,&H00FFFFFF,&H00FFFFFF,&H00000000,&HB0000000,1,0,0,0,100,100,0,0,3,24,0,5,60,60,0,1',
           'Style: Sub,DejaVu Sans,30,&H00FFFFFF,&H00FFFFFF,&H00000000,&HB0000000,0,0,0,0,100,100,0,0,3,14,0,5,60,60,0,1',
           '', '[Events]', 'Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text']
    end = ass_time(T1 - T0)
    for j, (_, label) in enumerate(CASES):
        x = int(COL_W * (j + 0.5))
        ass.append(f'Dialogue: 1,0:00:00.00,{end},Label,,0,0,0,,{{\\pos({x},24)\\an8}}{label}')
        ass.append(f'Dialogue: 1,0:00:00.00,{end},Scen,,0,0,0,,{{\\pos({x},92)\\an8}}{cfg["label"]}')
    for k in range(n):
        a, b = ass_time(k / FPS), ass_time((k + 1) / FPS)
        for j, e in enumerate(errors):
            x = int(COL_W * (j + 0.5))
            ass.append(f'Dialogue: 1,{a},{b},Err,,0,0,0,,{{\\pos({x},{H - 90})\\an2}}||e_p|| = {e[k] * 1e3:5.0f} mm')
        if k % 3 == 0:
            ass.append(f'Dialogue: 1,{a},{ass_time((k + 3) / FPS)},Time,,0,0,0,,{{\\pos({W // 2},{H - 24})\\an2}}t = {tv[k]:4.1f} s')
    ass.append(f'Dialogue: 2,0:00:00.00,0:00:02.50,Title,,0,0,0,,{{\\pos({W // 2},{H // 2 - 50})\\an5\\fad(0,400)}}{cfg["title"]}')
    ass.append(f'Dialogue: 2,0:00:00.00,0:00:02.50,Sub,,0,0,0,,{{\\pos({W // 2},{H // 2 + 50})\\an5\\fad(0,400)}}{SUB}')
    ass_file = f'{work}/overlay.ass'
    with open(ass_file, 'w') as f:
        f.write('\n'.join(ass) + '\n')

    ff = imageio_ffmpeg.get_ffmpeg_exe()
    cmd = [ff, '-y', '-hide_banner', '-loglevel', 'error']
    for lst in inputs:
        cmd += ['-f', 'concat', '-safe', '0', '-i', lst]
    chains = ''.join(f'[{j}:v]fps={FPS},scale={COL_W}:{H},setsar=1[c{j}];' for j in range(len(inputs)))
    stack = ''.join(f'[c{j}]' for j in range(len(inputs))) + f'hstack=inputs={len(inputs)}[s];'
    fc = chains + stack + f"[s]ass='{ass_file}':fontsdir='{FONTS}'[v]"
    out = f'{OUT}/{S}_comparison.mp4'
    cmd += ['-filter_complex', fc, '-map', '[v]', '-r', str(FPS), '-frames:v', str(n),
            '-c:v', 'libx264', '-preset', 'slow', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out]
    subprocess.run(cmd, check=True)
    print('written', out)


if __name__ == '__main__':
    main()
