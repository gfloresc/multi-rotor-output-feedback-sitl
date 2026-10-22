# Supplementary video

[`supplementary_video.mp4`](supplementary_video.mp4): 1:25, 1920×1080 at 30 fps, H.264/AAC, narrated in English.
PX4 software-in-the-loop with Gazebo Harmonic, a Holybro x500 model with thrust-to-weight 3.5, in real time.

## Segments

1. **Title slide:** title, authors and affiliations, and the logos of RAPTOR Lab and of the four institutions.
2. **Setup:** the controller (barrier Lyapunov functions, extended high-gain observers, position and attitude
   measured) running as a PX4 module in place of the position and attitude controllers; the PX4 cascade it is
   compared with.
3. **S1:** helix with the synthetic force and torque disturbances of the paper at scale 1.0. The large lateral pulse
   acts at about t = 3.5 s.
4. **Hover with gusts:** mean wind of 6 m/s toward +y with three 1-cosine gusts of ±9 m/s (t = 1, 2.5 and 4 s).
5. **Helix with gusts:** the same wind along the helix.
6. **Model error:** the helix with gusts on a vehicle with mass ×1.3 and inertia ×1.2; every controller keeps its
   nominal parameters.
7. **Code** and the reference of the CDC version, with the logos.

In every flight segment the panels are, left to right, **Proposed (BLF)** (airframe 4063), **PX4 (tuned)** (the PX4
multicopter cascade with the gains of `results/px4_tuned.json`) and **PX4 (default)** (factory x500 gains, only
`MPC_Z_VEL_MAX_DN = 3 m/s`). Green: the position reference (sphere) and the whole reference path (dots); orange: the
trail of the vehicle. Under each panel, ‖e_p‖ drawn live (linear axes for the helices, logarithmic for hover); t = 0
is the start of the scenario. Each panel is a single flight (simulation seed 70001). The header gives the RMS of
‖e_p‖ over 1 < t ≤ 6 s, median of the journal campaign (S1: six runs per controller; the others: three):

| segment | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| S1, scale 1.0 | 188 mm | 438 mm | 765 mm |
| hover, gusts | 27 mm | 348 mm | 322 mm |
| helix, gusts | 67 mm | 301 mm | 385 mm |
| helix, gusts, mass ×1.3, inertia ×1.2 | 118 mm | 245 mm | 373 mm |

## How it is made

- **Flights:** `scripts/record_videos.sh <scenario>` starts a Gazebo server with an offscreen GPU camera, one PX4
  SITL instance and `scripts/video_flight.py` (takeoff, settle, the scenario, brake and land; the Gazebo world
  `blf_world_video.sdf` of `scripts/make_video_world.py` adds the follow camera and the reference and trail markers
  through the `BlfVideoSystem` plugin). `scripts/record_videos_v3.sh` records the BLF panel of every scenario with
  airframe 4063; `scripts/compose_video_v2.py <scenario>` synchronizes the three flights on the start of the
  scenario and draws the comparison clip of each scenario (`results/videos/v3/`).
- **Supplementary video:** `scripts/setup_media_env.sh` (once: `.venv-media` with the offline Kokoro voice, the
  Carlito font and the logos), `.venv-media/bin/python scripts/video_narration.py` (narration) and
  `python3 scripts/supplementary_video.py` (white slides, the clips under their headers, narration mixed and
  loudness-normalized, no metadata). The logos of the institutions come from Wikimedia Commons
  (`setup_media_env.sh`); the RAPTOR Lab logo is `media/raptorlogo.png`.
