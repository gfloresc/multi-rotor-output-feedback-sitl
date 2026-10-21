#!/usr/bin/env python3
"""Comparison video v2 of one scenario, three panels side by side: Proposed (BLF) | PX4 (tuned) | PX4 (default).

usage: compose_video_v2.py <scenario of video_flight.py> [--gamp A] [--wspd W] [--preview k]
   --preview k: write only the title card and output frame k as PNG (results/videos/v2/preview_<scenario>_*.png)

Inputs (VID=v2 record_videos.sh): logs/video/v2/<scenario>_<ctrl>.ulg and logs/video/v2/frames_<scenario>_<ctrl>/,
ctrl = blf, px4t, px4d. Output: results/videos/v2/<scenario>_comparison.mp4 (1920x1080, 30 fps, H.264).

  - title card of 3 s (scenario and conditions), then the scenario, time -1 s to 8.5 s, without text over the scene
    except the controller name, small, in the upper-left corner of each panel;
  - under each panel, ||e_p|| of that run drawn live up to the current time, same axes in the three panels (linear
    for the helices, logarithmic for hover, where the errors differ by two orders of magnitude);
  - every frame is drawn with matplotlib in the plotting style of the paper's Python simulation (postprocess.py rcParams:
    Computer Modern (cmr10 + mathtext cm), full box, ticks inward, fine dotted grid, framed legend, axis labels with
    units); no text is drawn by ffmpeg.
Synchronization as compose_video.py: the camera frames carry the simulation time, the scenario start of every run is
read from its ULog (first blf_debug sample with t_scen >= 0), and every output frame takes the nearest camera frame.
"""
import argparse
import csv
import os
import subprocess

import imageio_ffmpeg
import numpy as np
from PIL import Image

import postprocess as pp  # noqa: F401  (rcParams of plots.py)
import matplotlib.pyplot as plt  # noqa: E402
from paths import ROOT
from ulog_tools import load, vec

LOGS = os.environ.get('BLF_VIDEO_LOGS', f'{ROOT}/logs/video/v2')
OUT = os.environ.get('BLF_VIDEO_OUT', f'{ROOT}/results/videos/v2')
FPS = 30
W, H, DPI = 1920, 1080, 100
T0, T1 = -1.0, 8.5
TITLE_S = 3.0
CASES = [('blf', 'Proposed (BLF)', 'k'), ('px4t', 'PX4 (tuned)', 'r'), ('px4d', 'PX4 (default)', (0.49, 0.18, 0.56))]
IMG_W, IMG_H = 616, 693            # camera 960x1080 (8:9) scaled into each 640 px column


def scenario_text(sc, gamp, wspd):
    """title and lines of the title card; gamp/wspd only for hover_gusts and helix_gusts (the other scenarios have
    the fixed conditions of video_flight.SCEN)"""
    vehicle = r'Vehicle: x500, thrust-to-weight 3.5 (PX4 SITL + Gazebo, real time, one flight per panel, same seed)'
    common = [r'Panels, left to right: Proposed (BLF)  $|$  PX4 (tuned)  $|$  PX4 (default: factory gains,'
              r' $\mathtt{MPC\_Z\_VEL\_MAX\_DN} = 3$ m/s)',
              r'Scene: green = position reference, orange = vehicle trail.   '
              r'Plots: position error norm $\|e_p\|$, same axes in the three panels']
    gusts = lambda w, g: (rf'Mean wind {w:g} m/s toward $+y$ (east) with three 1-cosine gusts of $+{g:g}$, $-{g:g}$, '
                          rf'$+{g:g}$ m/s at $t$ = 1, 2.5, 4 s')
    s1 = lambda scale: (rf'Helical reference of the paper; force and torque disturbances $\Delta^v$, $\Delta^\Upsilon$ of '
                        rf'the paper at scale {scale:.1f}; no wind')
    helix = r'Helical reference of S1 without the synthetic disturbances; '
    if sc == 's1':
        return 'Scenario S1: helix with synthetic disturbances (scale 1.0)', [s1(1.0), vehicle] + common
    if sc == 's1_scale03':
        return 'Scenario S1: helix with synthetic disturbances (scale 0.3)', [s1(0.3), vehicle] + common
    if sc == 'hover_gusts':
        return rf'Scenario S3: hover, wind {wspd:g} m/s + gusts of $\pm{gamp:g}$ m/s', [gusts(wspd, gamp), vehicle] + common
    if sc == 'helix_gusts':
        g = gusts(wspd, gamp)
        return (rf'Scenario S3: helix, wind {wspd:g} m/s + gusts of $\pm{gamp:g}$ m/s',
                [helix + g[0].lower() + g[1:], vehicle] + common)
    if sc == 'hover_wind9':
        return 'Scenario S3: hover, constant wind 9 m/s', [r'Constant wind of 9 m/s toward $+y$ (east), no gusts', vehicle] + common
    if sc == 'helix_wind9':
        return ('Scenario S3: helix, constant wind 9 m/s',
                [helix + r'constant wind of 9 m/s toward $+y$ (east), no gusts', vehicle] + common)
    if sc == 'helix_gusts_model':
        g = gusts(6.0, 9.0)
        return (r'Model error: helix, wind 6 m/s + gusts of $\pm 9$ m/s, mass $\times 1.3$, inertia $\times 1.2$',
                [helix + g[0].lower() + g[1:],
                 r'Simulated vehicle: x500 with 1.3 times the nominal mass (a load at the centre of mass; thrust-to-weight 2.69)'
                 r' and 1.2 times the nominal inertia',
                 r'All controllers keep their nominal parameters (BLF: nominal $m$ and $J$; PX4: unchanged gains and '
                 r'$\mathtt{MPC\_THR\_HOVER}$)'] + common)
    raise ValueError(sc)


def load_run(sc, case, tv):
    d = load(f'{LOGS}/{sc}_{case}.ulg', ['blf_debug'])['blf_debug']
    i0 = int(np.argmax(d['t_scen'] >= 0))
    t_start = d['timestamp_sample'][i0] * 1e-6 - d['t_scen'][i0]
    with open(f'{LOGS}/frames_{sc}_{case}/frames.csv') as f:
        rows = list(csv.DictReader(f))
    ts = np.array([float(r['sim_time_s']) for r in rows])
    grid = t_start + tv
    idx = np.clip(np.searchsorted(ts, grid), 1, len(ts) - 1)
    idx = np.where(np.abs(ts[idx - 1] - grid) <= np.abs(ts[idx] - grid), idx - 1, idx)
    gap = np.abs(ts[idx] - grid).max()
    if gap > 1.5 / FPS:
        print(f'warning: {sc} {case}: nearest camera frame up to {gap * 1e3:.0f} ms away')
    files = [f"{LOGS}/frames_{sc}_{case}/{rows[k]['file']}" for k in idx]
    tb = d['timestamp_sample'] * 1e-6 - t_start
    keep = (tb >= T0 - 0.1) & (tb <= T1 + 0.1)
    tb, err = tb[keep][::10], np.linalg.norm(vec(d, 'e_p'), axis=1)[keep][::10]      # 100 Hz for plotting
    w = (tb >= 0) & (tb <= 6)
    print(f'{sc} {case}: scenario start at sim time {t_start:.3f} s, max ||e_p|| in [0, 6] s = {err[w].max():.3f} m')
    return files, tb, err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('--gamp', type=float, default=3.0)
    ap.add_argument('--wspd', type=float, default=6.0)
    ap.add_argument('--preview', type=int, default=None)
    a = ap.parse_args()
    sc = a.scenario
    n = int(round((T1 - T0) * FPS))
    tv = T0 + np.arange(n) / FPS
    runs = [load_run(sc, case, tv) for case, _, _ in CASES]
    os.makedirs(OUT, exist_ok=True)
    plt.rcParams.update({'font.size': 15, 'legend.fontsize': 14, 'axes.linewidth': 0.9})

    ff = imageio_ffmpeg.get_ffmpeg_exe()
    out = f'{OUT}/{sc}_comparison.mp4'
    if a.preview is not None:
        class _Png:                       # preview: PNG of the title card and of frame k instead of the encoder
            stdin = None
        enc = _Png()
        shots = iter(['title', f'frame{a.preview}'])

        def emit(fig, times=1):
            fig.savefig(f'{OUT}/preview_{sc}_{next(shots)}.png', dpi=DPI, facecolor='w')
    else:
        enc = subprocess.Popen([ff, '-y', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                            '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow', '-crf', '18',
                            '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)

        def emit(fig, times=1):
            fig.canvas.draw()
            buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].tobytes()
            for _ in range(times):
                enc.stdin.write(buf)

    # title card
    title, lines = scenario_text(sc, a.gamp, a.wspd)
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='w')
    fig.text(0.5, 0.64, title, ha='center', va='center', fontsize=34)
    fig.add_artist(plt.Line2D([0.2, 0.8], [0.585, 0.585], color='k', lw=0.8))
    for k, s in enumerate(lines):
        fig.text(0.5, 0.52 - 0.055 * k, s, ha='center', va='center', fontsize=18)
    emit(fig, int(round(TITLE_S * FPS)))
    plt.close(fig)

    # scenario
    log_y = sc.startswith('hover')
    ymax = max(e[(t >= T0) & (t <= T1)].max() for _, t, e in runs)
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='w')
    ims, lines_, dots, ttxt = [], [], [], []
    for j, ((case, label, col), (files, tb, err)) in enumerate(zip(CASES, runs)):
        x0 = 640 * j
        ai = fig.add_axes([(x0 + 12) / W, (H - 12 - IMG_H) / H, IMG_W / W, IMG_H / H])
        ai.set_xticks([])
        ai.set_yticks([])
        ai.grid(False)
        for s in ai.spines.values():
            s.set_linewidth(0.9)
        ims.append(ai.imshow(np.zeros((IMG_H, IMG_W, 3), np.uint8), interpolation='nearest', aspect='auto'))
        ai.text(0.025, 0.975, label, transform=ai.transAxes, ha='left', va='top', fontsize=15,
                bbox=dict(boxstyle='square,pad=0.3', fc='w', ec='k', lw=0.7, alpha=0.85))
        ap_ = fig.add_axes([(x0 + 92) / W, 70 / H, (640 - 92 - 22) / W, (H - 12 - IMG_H - 70 - 34) / H])
        ln, = ap_.plot([], [], color=col, lw=1.8, label=r'$\|e_p\|$, ' + label)
        dt, = ap_.plot([], [], 'o', color=col, ms=5)
        ap_.set_xlim(T0, T1)
        if log_y:
            ap_.set_yscale('log')
            ap_.set_ylim(1e-4, 10 ** (np.ceil(np.log10(ymax)) + 0.8))     # headroom for the legend
            ap_.grid(True, which='both', ls=':', alpha=0.6)
        else:
            ap_.set_ylim(0.0, np.ceil(ymax * 1.4 * 10) / 10)          # headroom for the legend
        ap_.set_xlabel(r'$t\,[\mathrm{s}]$', labelpad=2)
        ap_.set_ylabel(r'$\|e_p\|\,[\mathrm{m}]$')
        ap_.legend(loc='upper right', handlelength=1.6)
        ttxt.append(ap_.text(0.02, 0.93, '', transform=ap_.transAxes, ha='left', va='top', fontsize=15))
        lines_.append(ln)
        dots.append(dt)
    for k in (range(n) if a.preview is None else [a.preview]):
        for j, (files, tb, err) in enumerate(runs):
            ims[j].set_data(np.asarray(Image.open(files[k]).convert('RGB').resize((IMG_W, IMG_H), Image.LANCZOS)))
            m = tb <= tv[k]
            lines_[j].set_data(tb[m], err[m])
            dots[j].set_data(tb[m][-1:], err[m][-1:])
            ttxt[j].set_text(rf'$t = {tv[k]:.1f}\,\mathrm{{s}}$')
        emit(fig)
    plt.close(fig)
    if a.preview is None:
        enc.stdin.close()
        enc.wait()
        print('written', out)


if __name__ == '__main__':
    main()
