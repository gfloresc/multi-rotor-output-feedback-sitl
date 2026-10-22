#!/usr/bin/env python3
"""Supplementary video of the journal paper (results/video_supp/supplementary_video.mp4, 1920x1080 at 30 fps).

Segments, each written as its own mp4 in results/video_supp/:
- 00_title: title slide (title, authors with affiliations, logos of the institutions);
- 01_setup: the controller and the PX4 SITL setup;
- 02_s1: S1, helix with synthetic disturbances at scale 1.0;
- 03_wind_card, 04_hover_gusts, 05_helix_gusts: hover and helix with 6 m/s wind and gusts of +-9 m/s;
- 06_model_card, 07_helix_gusts_model: the same helix with mass x1.3 and inertia x1.2, controllers nominal;
- 08_end: code and the CDC version, with the logos.
White slides in the style of a presentation (Carlito, a metric clone of Calibri: third_party/fonts,
scripts/setup_media_env.sh). The logos of the institutions are downloaded from Wikimedia Commons into third_party/logos
by setup_media_env.sh; the RAPTOR Lab logo is media/raptorlogo.png. The flight segments are the comparison videos of
results/videos/v3 (record_videos_v3.sh) without their title card, under a header with the scenario and the medians
of the journal campaign (videos/README.md). Narration: video_narration.py (results/video_supp/audio/); a segment
shorter than its narration holds its last frame.

usage: scripts/supplementary_video.py [--only 00,02] [--assemble-only]
"""
import argparse
import functools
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
LOGOS = os.path.join(ROOT, 'third_party', 'logos')
RAPTOR = os.path.join(ROOT, 'media', 'raptorlogo.png')
CLIP_T0 = 3.0         # length of the title card of the v3 clips [s]
W, H, FPS = 1920, 1080, 30
WHITE, INK, TEXT, MUTED, BLUE, RULE = ((255, 255, 255), (28, 40, 64), (45, 48, 54), (110, 116, 126),
                                       (0, 94, 184), (205, 210, 218))
CARLITO = os.path.join(ROOT, 'third_party', 'fonts', 'carlito')
FONTS = {'sans': 'Carlito-Regular.ttf', 'bold': 'Carlito-Bold.ttf', 'italic': 'Carlito-Italic.ttf'}
FF = imageio_ffmpeg.get_ffmpeg_exe()

TITLE = ('Output-Feedback Control of Multi-Rotor Vehicles with Predefined Error Bounds Under Large Disturbances: '
         'Theory and PX4 Software-in-the-Loop Validation')
AUTHORS = [('Gerardo Flores', '1'), ('Almuatazbellah M. Boker', '2'), ('Mohammad Al Janaideh', '3'),
           ('Mark W. Spong', '4')]
AFFILIATIONS = [('1', 'Texas A&M International University'), ('2', 'Virginia Tech'), ('3', 'University of Guelph'),
                ('4', 'The University of Texas at Dallas')]
REPO = 'github.com/gfloresc/multi-rotor-output-feedback-sitl'
CDC = 'Preliminary version: IEEE Conference on Decision and Control (CDC) 2025, doi:10.1109/CDC57313.2025.11312294'
# logos of the title and last slides, with their heights [px] for a similar visual weight
LOGO_ROW = [('raptor', 124), ('tamiu.png', 108), ('vt.png', 70), ('guelph.png', 82), ('utd.png', 62)]

# flight segments: clip, title, RMS of ||e_p|| [mm] (medians of the journal campaign: Proposed, PX4 tuned,
# PX4 default) and number of runs per cell
FLIGHTS = {
    '02_s1': ('s1_comparison', 'S1: helix under force and torque disturbances', (188, 438, 765), 6),
    '04_hover_gusts': ('hover_gusts_comparison', 'Hover with 6 m/s wind and gusts of ±9 m/s', (27, 348, 322), 3),
    '05_helix_gusts': ('helix_gusts_comparison', 'Helix with 6 m/s wind and gusts of ±9 m/s', (67, 301, 385), 3),
    '07_helix_gusts_model': ('helix_gusts_model_comparison', 'Helix with gusts, mass ×1.3 and inertia ×1.2',
                             (118, 245, 373), 3),
}
ORDER = ['00_title', '01_setup', '02_s1', '03_wind_card', '04_hover_gusts', '05_helix_gusts', '06_model_card',
         '07_helix_gusts_model', '08_end']


@functools.lru_cache(maxsize=None)
def font(key, size):
    return ImageFont.truetype(os.path.join(CARLITO, FONTS[key]), int(size))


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
    return lines + [cur]


def centered(d, y, text, key, size, fill):
    d.text(((W - d.textlength(text, font=font(key, size))) / 2, y), text, font=font(key, size), fill=fill)


def runs_width(d, runs, size):
    """Width of a line of (text, superscript) runs."""
    return sum(d.textlength(t, font=font('sans', size)) + d.textlength(s, font=font('sans', 0.6 * size)) for t, s in runs)


def draw_runs(d, x, y, runs, size, fill):
    """Text with superscripts (author affiliations) from (text, superscript) runs."""
    for t, s in runs:
        d.text((x, y), t, font=font('sans', size), fill=fill)
        x += d.textlength(t, font=font('sans', size))
        if s:
            d.text((x + 1, y - 0.12 * size), s, font=font('sans', 0.6 * size), fill=fill)
            x += d.textlength(s, font=font('sans', 0.6 * size)) + 1


@functools.lru_cache(maxsize=None)
def logo(name, height):
    """A logo scaled to a height: the institutions cropped to their visible part; RAPTOR Lab (drawn on black) as a
    dark rounded tile."""
    if name == 'raptor':
        im = Image.open(RAPTOR).convert('RGB').crop((150, 180, 1104, 1110))
        im = im.resize((int(height * im.width / im.height), height), Image.LANCZOS).convert('RGBA')
        mask = Image.new('L', im.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle((0, 0, im.width - 1, im.height - 1), radius=height // 8, fill=255)
        im.putalpha(mask)
        return im
    im = Image.open(os.path.join(LOGOS, name)).convert('RGBA')
    im = im.crop(im.getchannel('A').point(lambda a: 255 if a > 8 else 0).getbbox())
    return im.resize((int(height * im.width / im.height), height), Image.LANCZOS)


def logo_row(im, yc, gap=72):
    """The logos of RAPTOR Lab and of the four institutions, centered on one row (center height yc), under a
    thin rule."""
    tiles = [logo(n, h) for n, h in LOGO_ROW]
    total = sum(t.width for t in tiles) + gap * (len(tiles) - 1)
    d = ImageDraw.Draw(im)
    d.line((160, yc - 110, W - 160, yc - 110), fill=RULE, width=2)
    x = (W - total) // 2
    for t in tiles:
        im.alpha_composite(t, (x, yc - t.height // 2))
        x += t.width + gap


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
    return (255.0 + (np.asarray(img, float)[..., :3] - 255.0) * a).astype(np.uint8)


def write_still(name, im, seconds, ramp=0.5):
    """A still with fades from and to white, held as long as its narration needs."""
    base = np.asarray(im.convert('RGB'))
    wr = Writer(os.path.join(OUT, f'{name}.mp4'))
    n, nf = int(max(seconds, narration_length(name)) * FPS), int(ramp * FPS)
    for i in range(n):
        wr.write(fade(base, min(1.0, (i + 1) / nf, (n - i) / nf)))
    wr.close()


def slide(name, title, bullets, seconds=4.0, note=None):
    """Presentation slide: title at the top left, bullet points, an optional note at the bottom."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    x = 160
    d.text((x, 150), title, font=font('bold', 66), fill=INK)
    y = 310
    for b in bullets:
        lines = wrap(d, b, 'sans', 40, W - 2 * x - 60)
        d.ellipse((x + 4, y + 18, x + 16, y + 30), fill=BLUE)
        for ln in lines:
            d.text((x + 44, y), ln, font=font('sans', 40), fill=TEXT)
            y += 56
        y += 30
    if note:
        d.text((x, H - 170), note, font=font('italic', 32), fill=MUTED)
    write_still(name, im, seconds)


def cover(name, seconds=6.0):
    """Title slide: title, authors with affiliations, 'Supplementary video', logos at the bottom."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    y = 190
    for ln in wrap(d, TITLE, 'bold', 64, 1500):
        centered(d, y, ln, 'bold', 64, INK)
        y += 82
    y += 50
    runs = []
    for k, (n, s) in enumerate(AUTHORS):
        runs.append((n, s))
        if k < len(AUTHORS) - 1:
            runs.append((',  ', ''))
    draw_runs(d, (W - runs_width(d, runs, 40)) / 2, y, runs, 40, TEXT)
    y += 66
    aff = []
    for k, (s, n) in enumerate(AFFILIATIONS):
        aff.append(('', s))
        aff.append((n + ('     ' if k < len(AFFILIATIONS) - 1 else ''), ''))
    draw_runs(d, (W - runs_width(d, aff, 30)) / 2, y, aff, 30, MUTED)
    y += 90
    centered(d, y, 'Supplementary video', 'italic', 34, BLUE)
    logo_row(im, H - 140)
    write_still(name, im, seconds, ramp=0.6)


def end(name, seconds=5.0):
    """Last slide: code, the CDC version and the logos."""
    im = Image.new('RGBA', (W, H), (*WHITE, 255))
    d = ImageDraw.Draw(im)
    centered(d, 230, 'Code and simulation setup', 'bold', 66, INK)
    centered(d, 340, 'PX4 module, SITL scripts and Gazebo models', 'sans', 40, TEXT)
    centered(d, 410, REPO, 'sans', 40, BLUE)
    centered(d, 520, CDC, 'sans', 30, MUTED)
    logo_row(im, H - 140)
    write_still(name, im, seconds)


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
    """A v3 comparison clip under a header: the scenario, and below it the RMS medians of the controllers."""
    clip, title, rms, runs = FLIGHTS[name]
    s = 0.88
    cw, ch = int(W * s), int(H * s)
    cx, cy = (W - cw) // 2, H - ch - 14
    head = Image.new('RGB', (W, H), WHITE)
    d = ImageDraw.Draw(head)
    d.text((cx, 12), title, font=font('bold', 44), fill=INK)
    runs_txt = [(f'RMS position error, median of {runs} runs:', MUTED, 'sans')] + [
        (f'{n} {v} mm', c, k) for n, v, c, k in (('Proposed', rms[0], BLUE, 'bold'), ('PX4 tuned', rms[1], TEXT, 'sans'),
                                                 ('PX4 default', rms[2], TEXT, 'sans'))]
    x = cx
    for t, c, k in runs_txt:
        d.text((x, 66), t, font=font(k, 31), fill=c)
        x += d.textlength(t, font=font(k, 31)) + 34
    d.rectangle((cx - 2, cy - 2, cx + cw + 1, cy + ch + 1), outline=RULE, width=2)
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
        slide('01_setup', 'The controller inside the autopilot', [
            'Barrier Lyapunov functions keep the position, velocity and attitude errors within bounds chosen '
            'by the designer',
            'Extended high-gain observers estimate the velocities and the disturbances from position and attitude',
            'It runs as a PX4 module in place of the position and attitude controllers, with the PX4 estimator '
            'and control allocator, on an x500 quadrotor in Gazebo, in real time',
            'Compared with the PX4 cascade, tuned with the same protocol and with its factory gains'],
            6.0, note='In the flights: green, the reference; orange, the path of the vehicle.')
    if want('03'):
        slide('03_wind_card', 'Wind and gusts', [
            'No synthetic disturbances: the wind comes from the simulator',
            'Mean wind of 6 m/s, lateral to the helix, with three 1-cosine gusts of ±9 m/s'])
    if want('06'):
        slide('06_model_card', 'Model error', [
            'Mass ×1.3 and inertia ×1.2 in the simulator',
            'Every controller keeps its nominal parameters'])
    if want('08'):
        end('08_end')
    for name in FLIGHTS:
        if want(name):
            flight(name)
    assemble(ORDER, os.path.join(OUT, 'supplementary_video.mp4'))


if __name__ == '__main__':
    main()
