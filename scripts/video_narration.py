#!/usr/bin/env python3
"""Narration of the supplementary video: one wav per segment with a neural voice (Kokoro, offline).

Each segment has a list of (start time [s], sentence). In the flight segments the time is that of the clip, whose
t = 0 is the scenario time -1 s (the clips of results/videos/v3 without their title card), so the S1 pulse
(scenario t = 3.5 s) is at 4.5 s and the gusts (t = 1, 2.5, 4 s) at 2, 3.5 and 5 s. Writes
results/video_supp/audio/<segment>.wav (24 kHz mono) and durations.json, the length each segment needs to hold its
narration; supplementary_video.py extends the segments to it and mixes the wavs.

    .venv-media/bin/python scripts/video_narration.py [--voice af_heart] [--speed 1.0]

Needs .venv-media and the model in third_party/kokoro/ (scripts/setup_media_env.sh).
"""
import argparse
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(ROOT, 'third_party', 'kokoro')
AUDIO = os.path.join(ROOT, 'results', 'video_supp', 'audio')
RATE = 24000
TAIL = 0.8  # silence after the last sentence of a segment [s]

NARRATION = {
    '00_title': [(1.0, 'A multi-rotor keeps its tracking errors inside bounds chosen by the designer, '
                       'under large disturbances, with the controller running inside the PX4 autopilot.')],
    '01_setup': [(0.3, 'Barrier functions bound the errors, and high-gain observers estimate the velocities and '
                       'the disturbances from position and attitude. '
                       'It is compared with the PX4 cascade, with factory and with tuned gains.')],
    '02_s1': [(0.1, 'Left, the proposed controller. Center and right, the PX4 cascade.'),
              (4.7, 'Now, a large lateral pulse. The error rises, and comes back.'),
              (9.0, 'Over six runs, its position error is two to four times smaller.')],
    '03_wind_card': [(0.3, 'Next, no synthetic disturbances: wind and gusts from the simulator.')],
    '04_hover_gusts': [(0.3, 'In hover, the observers estimate the wind force, and the controller cancels it.'),
                       (5.6, 'Each gust leaves a bump of a few centimeters.')],
    '05_helix_gusts': [(0.3, 'Along the helix, with the same gusts, the proposed controller stays on the reference, '
                             'while both cascades are pushed away from it.')],
    '06_model_card': [(0.3, 'Finally, a heavier vehicle, while every controller keeps its nominal parameters.')],
    '07_helix_gusts_model': [(0.3, 'The observers absorb the model error as one more disturbance, '
                                   'and the proposed controller still tracks more closely than both cascades.')],
    '08_end': [(0.5, 'The PX4 module and the simulation scripts are available.')],
}


def synth(kokoro, text, voice, speed):
    audio, rate = kokoro.create(text, voice=voice, speed=speed, lang='en-us')
    assert rate == RATE, rate
    return np.asarray(audio, np.float32)


def main():
    from kokoro_onnx import Kokoro
    import soundfile as sf

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--voice', default='af_heart', help='Kokoro voice (af_heart, am_michael, bf_emma, bm_george, ...)')
    ap.add_argument('--speed', type=float, default=1.0)
    a = ap.parse_args()
    kokoro = Kokoro(os.path.join(MODEL, 'kokoro-v1.0.onnx'), os.path.join(MODEL, 'voices-v1.0.bin'))
    os.makedirs(AUDIO, exist_ok=True)
    durations = {}
    for seg, lines in NARRATION.items():
        clips = [(t, synth(kokoro, s, a.voice, a.speed)) for t, s in lines]
        for (t, x), nxt in zip(clips, [c[0] for c in clips[1:]] + [None]):
            end = t + len(x) / RATE
            if nxt is not None and end > nxt - 0.2:
                print(f'warning: {seg} sentence at {t} s ends at {end:.2f} s, next one starts at {nxt} s')
        total = max(t + len(x) / RATE for t, x in clips) + TAIL
        track = np.zeros(int(total * RATE), np.float32)
        for t, x in clips:
            i = int(t * RATE)
            track[i:i + len(x)] += x
        sf.write(os.path.join(AUDIO, f'{seg}.wav'), track, RATE)
        durations[seg] = round(total, 2)
        print(f'{seg}: {total:.2f} s')
    json.dump(durations, open(os.path.join(AUDIO, 'durations.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
