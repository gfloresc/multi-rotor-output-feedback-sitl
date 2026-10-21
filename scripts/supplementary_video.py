#!/usr/bin/env python3
"""Supplementary video of the journal paper (results/video_supp/supplementary_video.mp4, 1920x1080 at 30 fps).

Segments, each written as its own mp4 in results/video_supp/:
- 00_title: cover, a frame of the BLF flight of S1 (logs/video/v3/frames_s1_blf) with the title, authors and
  institutions;
- 01_setup: the controller and the PX4 SITL setup;
- 02_s1: S1, helix with synthetic disturbances at scale 1.0;
- 03_wind_card, 04_hover_gusts, 05_helix_gusts: hover and helix with 6 m/s wind and gusts of +-9 m/s;
- 06_model_card, 07_helix_gusts_model: the same helix with mass x1.3 and inertia x1.2, controllers nominal;
- 08_end: code.
The flight segments are the comparison videos of results/videos/v3 (record_videos_v3.sh) without their title card,
scaled under a header with the scenario and the medians of the journal campaign (videos/README.md). Narration:
video_narration.py (results/video_supp/audio/); a segment shorter than its narration holds its last frame. Text in
Carlito (third_party/fonts, scripts/setup_media_env.sh), dark cards and cover as in the Go2 video.

usage: scripts/supplementary_video.py [--only 00,02] [--assemble-only]
"""
import argparse
import functools
import glob
import json
import os
import re
import subprocess

import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from paths import ROOT

OUT = os.path.join(ROOT, 'results', 'video_supp')
AUDIO = os.path.join(OUT, 'audio')
CLIPS = os.path.join(ROOT, 'results', 'videos', 'v3')
COVER_FRAMES = os.path.join(ROOT, 'logs', 'video', 'v3', 'frames_s1_blf')
COVER_T = 61.5        # simulation time of the cover frame [s]: S1 helix flown, trail and reference drawn
CLIP_T0 = 3.0         # length of the title card of the v3 clips [s]
W, H, FPS = 1920, 1080, 30
DARK, ACCENT, LIGHT, GREY = (20, 22, 26), (90, 170, 255), (245, 245, 245), (185, 190, 198)
CARLITO = os.path.join(ROOT, 'third_party', 'fonts', 'carlito')
FONTS = {'sans': 'Carlito-Regular.ttf', 'bold': 'Carlito-Bold.ttf', 'italic': 'Carlito-Italic.ttf'}
FF = imageio_ffmpeg.get_ffmpeg_exe()

TITLE = ('Output-Feedback Control of Multi-Rotor Vehicles with Predefined Error Bounds Under Large Disturbances: '
         'Theory and PX4 Software-in-the-Loop Validation')
AUTHORS = 'Gerardo Flores, Almuatazbellah M. Boker,\nMohammad Al Janaideh, Mark W. Spong'
INSTITUTIONS = ('Texas A&M International University, Virginia Tech,\n'
                'University of Guelph, The University of Texas at Dallas')
REPO = 'github.com/gfloresc/multi-rotor-output-feedback-sitl'
CDC = 'Preliminary version: IEEE CDC 2025, doi:10.1109/CDC57313.2025.11312294'

# flight segments: clip, kicker, title, RMS of ||e_p|| [mm] (medians of the journal campaign: Proposed, PX4 tuned,
# PX4 default) and number of runs per cell
FLIGHTS = {
    '02_s1': ('s1_comparison', 'Scenario S1', 'Helix under force and torque disturbances', (188, 438, 765), 6),
    '04_hover_gusts': ('hover_gusts_comparison', 'Wind and gusts', 'Hover, 6 m/s wind with gusts of ±9 m/s',
                       (27, 348, 322), 3),
    '05_helix_gusts': ('helix_gusts_comparison', 'Wind and gusts', 'Helix, 6 m/s wind with gusts of ±9 m/s',
                       (67, 301, 385), 3),
    '07_helix_gusts_model': ('helix_gusts_model_comparison', 'Model error',
                             'Helix with gusts, mass ×1.3 and inertia ×1.2', (118, 245, 373), 3),
}
ORDER = ['00_title', '01_setup', '02_s1', '03_wind_card', '04_hover_gusts', '05_helix_gusts', '06_model_card',
         '07_helix_gusts_model', '08_end']


@functools.lru_cache(maxsize=None)
def font(key, size):
    return ImageFont.truetype(os.path.join(CARLITO, FONTS[key]), int(size))


def spaced(d, xy, s, size, fill, track=4, key='bold'):
    """Letter-spaced capitals (section kicker); returns its width."""
    x, y = xy
    f = font(key, size)
    for ch in s.upper():
        d.text((x, y), ch, font=f, fill=fill)
        x += d.textlength(ch, font=f) + track
    return x - xy[0]


def wrap(d, text, key, size, width):
    """Greedy word wrap to a pixel width."""
    lines, cur = [], ''
    for w in text.split():
        cand = f'{cur} {w}'.strip()
        if cur and d.textlength(cand, font=font(key, size)) > width:
            lines.append(cur)
            cur = w
        else:
            cur = cand
    return '\n'.join(lines + [cur])


class Writer:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.proc = subprocess.Popen(
            [FF, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS),
             '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', '-crf', '18', '-preset', 'slow',
             '-movflags', '+faststart', path], stdin=subprocess.PIPE)

    def write(self, img):
        self.proc.stdin.write(np.ascontiguousarray(np.asarray(img, np.uint8)[..., :3]).tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        print(f'written {self.path}')


def narration_length(name):
    f = os.path.join(AUDIO, 'durations.json')
    return float(json.load(open(f)).get(name, 0.0)) if os.path.exists(f) else 0.0


def media_duration(path):
    err = subprocess.run([FF, '-i', path], capture_output=True, text=True).stderr
    h, m, s = re.search(r'Duration: (\d+):(\d+):([\d.]+)', err).groups()
    return 3600 * int(h) + 60 * int(m) + float(s)


def fade(img, a):
    return (np.asarray(DARK, float) + (np.asarray(img, float)[..., :3] - DARK) * a).astype(np.uint8)


def write_still(name, im, seconds, ramp=0.5):
    """A still with fades from and to the dark background, held as long as its narration needs."""
    base = np.asarray(im.convert('RGB'))
    wr = Writer(os.path.join(OUT, f'{name}.mp4'))
    n, nf = int(max(seconds, narration_length(name)) * FPS), int(ramp * FPS)
    for i in range(n):
        wr.write(fade(base, min(1.0, (i + 1) / nf, (n - i) / nf)))
    wr.close()


def card(name, kicker, title, body='', seconds=4.0, extra=None):
    """Dark section card: letter-spaced kicker, title, body text; `extra` in the accent colour."""
    im = Image.new('RGB', (W, H), DARK)
    d = ImageDraw.Draw(im)
    x, y = 260, 300
    d.rectangle((x, y, x + 60, y + 4), fill=ACCENT)
    spaced(d, (x, y + 30), kicker, 22, ACCENT)
    d.multiline_text((x, y + 80), title, font=font('sans', 64), fill=LIGHT, spacing=16)
    y += 80 + 90 * (title.count('\n') + 1) + 20
    if extra:
        d.text((x, y), extra, font=font('sans', 40), fill=ACCENT)
        y += 80
    if body:
        d.multiline_text((x, y), body, font=font('sans', 32), fill=GREY, spacing=14)
    write_still(name, im, seconds)


def cover(name, seconds=6.0):
    """Cover: the BLF flight of S1 on the right under a dark gradient; title, authors and institutions."""
    frames = sorted(glob.glob(os.path.join(COVER_FRAMES, '*.jpg')))
    f = min(frames, key=lambda p: abs(int(os.path.basename(p)[:15]) / 1e9 - COVER_T))
    shot = Image.open(f).convert('RGB')                  # 960x1080, camera of the BLF panel
    im = Image.new('RGBA', (W, H), (*DARK, 255))
    x0 = W - shot.width
    im.paste(shot, (x0, 0))
    grad = np.zeros((H, W, 4), np.uint8)
    grad[..., :3] = DARK
    u = np.clip((np.arange(W) - x0) / 720.0, 0, 1)
    grad[..., 3] = ((1 - u * u * (3 - 2 * u)) * 255).astype(np.uint8)[None, :]   # smoothstep into the shot
    im.alpha_composite(Image.fromarray(grad))
    d = ImageDraw.Draw(im)
    x, w = 120, 800
    d.rectangle((x, 220, x + 60, 224), fill=ACCENT)
    title = wrap(d, TITLE, 'sans', 52, w)
    d.multiline_text((x, 252), title, font=font('sans', 52), fill=LIGHT, spacing=14)
    y = 252 + 66 * (title.count('\n') + 1) + 46
    d.multiline_text((x, y), AUTHORS, font=font('bold', 34), fill=LIGHT, spacing=10)
    y += 2 * 46 + 26
    d.multiline_text((x, y), INSTITUTIONS, font=font('sans', 28), fill=GREY, spacing=10)
    spaced(d, (x, y + 2 * 40 + 60), 'Supplementary video', 20, ACCENT)
    write_still(name, im, seconds, ramp=0.6)


def clip_frames(path):
    """RGB frames of a v3 clip after its title card."""
    p = subprocess.Popen([FF, '-loglevel', 'error', '-ss', f'{CLIP_T0}', '-i', path, '-f', 'rawvideo',
                          '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    n = W * H * 3
    while True:
        b = p.stdout.read(n)
        if len(b) < n:
            break
        yield np.frombuffer(b, np.uint8).reshape(H, W, 3)
    p.wait()


def flight(name):
    """A v3 comparison clip scaled under a header: scenario, and the RMS medians of the three controllers."""
    clip, kicker, title, rms, runs = FLIGHTS[name]
    s = 0.88
    cw, ch = int(W * s), int(H * s)
    cx, cy = (W - cw) // 2, H - ch - 6
    head = Image.new('RGB', (W, H), DARK)
    d = ImageDraw.Draw(head)
    d.rectangle((cx, 22, cx + 60, 25), fill=ACCENT)
    spaced(d, (cx, 34), kicker, 18, ACCENT)
    d.text((cx, 62), title, font=font('sans', 38), fill=LIGHT)
    right = cx + cw
    lab = f'RMS position error, median of {runs} runs'
    f18 = font('bold', 18)
    lw = sum(d.textlength(c, font=f18) + 4 for c in lab.upper())
    spaced(d, (right - lw, 34), lab, 18, GREY)
    parts = [('Proposed', rms[0], ACCENT), ('PX4 tuned', rms[1], LIGHT), ('PX4 default', rms[2], LIGHT)]
    f = font('sans', 34)
    txt = [f'{n}  {v} mm' for n, v, _ in parts]
    gap = 44
    tw = sum(d.textlength(t, font=f) for t in txt) + gap * (len(txt) - 1)
    x = right - tw
    for t, (_, _, c) in zip(txt, parts):
        d.text((x, 64), t, font=f, fill=c)
        x += d.textlength(t, font=f) + gap
    base = np.asarray(head).copy()
    wr = Writer(os.path.join(OUT, f'{name}.mp4'))
    nf = int(0.4 * FPS)
    for i, fr in enumerate(clip_frames(os.path.join(CLIPS, f'{clip}.mp4'))):
        img = base.copy()
        img[cy:cy + ch, cx:cx + cw] = np.asarray(Image.fromarray(fr).resize((cw, ch), Image.LANCZOS))
        wr.write(fade(img, min(1.0, (i + 1) / nf)))
    wr.close()


def assemble(names, out):
    """Concatenate the segments with their narration (silence without one); a segment shorter than its narration
    holds its last frame; the narration is loudness-normalized."""
    n = len(names)
    vin, ain, filt = [], [], []
    for i, nm in enumerate(names):
        c = os.path.join(OUT, f'{nm}.mp4')
        wav = os.path.join(AUDIO, f'{nm}.wav')
        dv = media_duration(c)
        da = media_duration(wav) if os.path.exists(wav) else 0.0
        dur = max(dv, da)
        vin += ['-i', c]
        ain += ['-i', wav] if os.path.exists(wav) else ['-f', 'lavfi', '-t', f'{dur:.3f}', '-i',
                                                        'anullsrc=r=48000:cl=stereo']
        filt.append(f'[{i}:v]fps={FPS},setsar=1,format=yuv420p,'
                    f'tpad=stop_mode=clone:stop_duration={max(0.0, da - dv):.3f}[v{i}]')
        filt.append(f'[{n + i}:a]aresample=48000,aformat=channel_layouts=stereo,apad,atrim=0:{dur:.3f},'
                    f'asetpts=PTS-STARTPTS[a{i}]')
    filt.append(''.join(f'[v{i}][a{i}]' for i in range(n)) + f'concat=n={n}:v=1:a=1[vout][acat]')
    filt.append('[acat]loudnorm=I=-16:TP=-1.5:LRA=11,aresample=48000[aout]')
    subprocess.run([FF, '-y', '-loglevel', 'error', *vin, *ain, '-filter_complex', ';'.join(filt),
                    '-map', '[vout]', '-map', '[aout]', '-vcodec', 'libx264', '-crf', '20', '-preset', 'slow',
                    '-acodec', 'aac', '-b:a', '160k', '-map_metadata', '-1', '-movflags', '+faststart', out],
                   check=True)
    print(f'written {out} ({media_duration(out):.1f} s)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--only', default='', help='comma-separated segment numbers to (re)build, e.g. 00,02')
    ap.add_argument('--assemble-only', action='store_true')
    a = ap.parse_args()
    only = set(filter(None, a.only.split(',')))
    want = lambda k: not a.assemble_only and (not only or k[:2] in only)  # noqa: E731
    if want('00'):
        cover('00_title')
    if want('01'):
        card('01_setup', 'PX4 software-in-the-loop', 'The controller inside the autopilot',
             'Barrier Lyapunov functions bound the position, velocity and attitude errors; extended\n'
             'high-gain observers estimate velocities and disturbances from position and attitude.\n'
             'It runs as a PX4 module in place of the position and attitude controllers, with the PX4\n'
             'estimator and control allocator, on an x500 quadrotor in Gazebo, in real time.\n\n'
             'Compared with the PX4 cascade: tuned with the same protocol, and with factory gains.\n'
             'In the flights: green, the reference; orange, the path of the vehicle.', 6.0)
    if want('03'):
        card('03_wind_card', 'Wind and gusts', 'Wind from the simulator',
             'No synthetic disturbances: a mean wind of 6 m/s, lateral to the helix,\n'
             'with three 1-cosine gusts of ±9 m/s')
    if want('06'):
        card('06_model_card', 'Model error', 'Heavier vehicle, nominal controllers',
             'Mass ×1.3 and inertia ×1.2 in the simulator; every controller\n'
             'keeps its nominal parameters')
    if want('08'):
        card('08_end', 'Code', 'PX4 module, SITL scripts and Gazebo models', CDC, 5.0, extra=REPO)
    for name in FLIGHTS:
        if want(name):
            flight(name)
    assemble(ORDER, os.path.join(OUT, 'supplementary_video.mp4'))


if __name__ == '__main__':
    main()
