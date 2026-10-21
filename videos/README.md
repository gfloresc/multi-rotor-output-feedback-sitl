# Comparison videos

Seven videos compare three controllers flying the same scenario on the same simulated quadrotor. The setup is PX4
software-in-the-loop with Gazebo Harmonic, a Holybro x500 model with thrust-to-weight 3.5, in real time.

## Layout of every video

- **Title card (3 s):** the scenario and its conditions.
- **Panels, left to right:**
  - **Proposed (BLF):** the output-feedback controller of the journal version. It uses barrier Lyapunov function
    position and attitude control, with extended high-gain observers that estimate and compensate the disturbances.
    The position law places the barrier on xi = e_v − alpha (bound b) instead of on the velocity error, with the
    position term weighted by gamma and the damping −xi (sigma + sigma^b xi²/(b² − xi²)). It runs as the PX4 module
    `blf_control` (airframe 4063, gains `results/xi_tune/xi_final_gains.json`).
  - **PX4 (tuned):** the standard PX4 multicopter cascade (position, velocity, attitude and rate loops) with tuned
    gains (`results/px4_tuned.json`).
  - **PX4 (default):** the same cascade with the factory x500 gains. The only change is `MPC_Z_VEL_MAX_DN = 3 m/s`,
    because the factory 1.5 m/s is below the descent rate of the helix.
- **Scene:**
  - **Green sphere:** the current position reference.
  - **Green dots:** the whole reference helix, drawn when the scenario starts.
  - **Orange dots:** the trail of the vehicle since the scenario started.
  - The camera follows the vehicle.
- **Plot under each panel:** the position error norm ‖e_p‖, drawn live up to the current time.
  - The axes are the same in the three panels: linear for the helices, logarithmic for hover.
  - Time t = 0 is the start of the scenario. The video runs from t = −1 s to t = 8.5 s; the helix reference lasts
    6 s and is followed by braking and hold.
  - In the helix videos, ‖e_p‖ jumps to about 0.6 m at t = 0 for every controller: the helix starts 0.6 m away from
    the hover point. The interesting part is how fast each controller removes that offset and what error remains.
- **Wind:** where there is wind, it blows toward +y (east), lateral to the direction in which the helix advances.
- **Gusts:** 1-cosine profiles of amplitude +A, −A and +A, at t = 1, 2.5 and 4 s.

**Each video is a single flight per panel** (simulation seed 70001). The BLF panel was recorded with airframe 4063
in its final configuration; the PX4 panels are the recordings of the video set v2 (same world, seed and PX4 cascade).
The numbers below are the medians of the journal campaign: S1 six runs per controller (`results/S1_J2_*`,
`S2_J_*`), S3 three runs (BLF `S3J2_runs.json`, `S3J2gust_runs.json`; PX4 `S3J_runs.json`, `S3Jgust_runs.json`).
The RMS of the BLF flights in the videos is within 15 mm of them (S1 scale 1.0: 203 mm against a median of 188 mm;
S1 at full scale varies widely from flight to flight).
The metrics are:
- **RMS:** RMS of ‖e_p‖ over 1 < t ≤ 6 s.
- **max|e_p1|:** the peak error along the direction of advance of the helix. The conference paper specifies a bound
  of 0.097 m on it.

## 1. S1 helix with synthetic disturbances, scale 1.0 — [`s1_comparison.mp4`](s1_comparison.mp4)

**Scenario:** helical reference (S1 of the paper) under the synthetic force and torque disturbances Δv and ΔΥ of the
paper at full scale. There is no wind and the vehicle is nominal.

**What to look for:**
- **Trail vs. reference:** the orange trail of the proposed controller stays on the green helix, except for a short
  excursion when the large lateral disturbance pulse acts, at about t = 3.5 s.
- **PX4 (default):** it drifts away from the helix along the whole manoeuvre.
- **PX4 (tuned):** it follows the helix more closely than the default gains.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 188 | 438 | 765 |
| max\|e_p1\| [m] | 0.065 | 0.092 | 0.331 |

## 2. S1 helix with synthetic disturbances, scale 0.3 — [`s1_scale03_comparison.mp4`](s1_scale03_comparison.mp4)

**Scenario:** the same helix with the disturbances scaled to 30 %. There is no wind and the vehicle is nominal.

**What to look for:**
- **Proposed (BLF):** its trail overlays the reference almost exactly.
- **PX4 cascades:** both lag the reference and cut the turns of the helix. This error comes mostly from the
  manoeuvre itself, since the disturbance is small here.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 75 | 242 | 487 |
| max\|e_p1\| [m] | 0.066 | 0.096 | 0.210 |

## 3. Hover under a constant wind of 9 m/s — [`hover_wind9_comparison.mp4`](hover_wind9_comparison.mp4)

**Scenario:** hold a fixed position under a steady wind of 9 m/s toward +y. The vehicle is nominal.

**What to look for:**
- **Proposed (BLF):** the observer estimates the aerodynamic force and the controller cancels it, so the vehicle
  stays on the reference sphere. Its error, about 1 mm, is at the bottom of the log-scale plot.
- **PX4 cascades:** both hold a steady offset downwind, visible as a gap between the vehicle and the green sphere and
  as a flat error curve in the plot. PX4 tuned shows the larger offset because of its smaller velocity integral
  gain.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 1 | 499 | 188 |
| max\|e_p1\| [m] | 0.001 | 0.003 | 0.003 |

(In hover the wind acts along y, so ‖e_p‖ is the relevant metric. e_p1 is the error along x.)

## 4. Hover with 6 m/s wind and gusts of ±9 m/s — [`hover_gusts_comparison.mp4`](hover_gusts_comparison.mp4)

**Scenario:** hover under a mean wind of 6 m/s with three gusts of ±9 m/s, so the wind ranges from −3 to 15 m/s. This
is the most intense case of the gust sweep in the paper. The vehicle is nominal.

**What to look for:**
- **Proposed (BLF):** each gust appears in the plot as a short bump of a few centimetres, which the controller removes
  within about a second.
- **PX4 cascades:** they sit 0.2–0.3 m downwind, and each gust pushes them further, up to about 0.6 m for PX4
  (default).

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 27 | 348 | 322 |
| max\|e_p1\| [m] | 0.001 | 0.003 | 0.006 |

## 5. Helix under a constant wind of 9 m/s — [`helix_wind9_comparison.mp4`](helix_wind9_comparison.mp4)

**Scenario:** the S1 helix, without the synthetic disturbances, under a steady lateral wind of 9 m/s. The vehicle is
nominal.

**What to look for:**
- **Proposed (BLF):** the trail stays on the helix, with an error of a few centimetres.
- **PX4 (tuned):** its trail is displaced downwind from the green helix by 0.3–0.5 m.
- **PX4 (default):** it oscillates around the helix, with deviations of up to about 0.4 m.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 62 | 408 | 238 |
| max\|e_p1\| [m] | 0.067 | 0.105 | 0.215 |

## 6. Helix with 6 m/s wind and gusts of ±9 m/s — [`helix_gusts_comparison.mp4`](helix_gusts_comparison.mp4)

**Scenario:** the S1 helix, without the synthetic disturbances, under a mean wind of 6 m/s with gusts of ±9 m/s. The
vehicle is nominal.

**What to look for:**
- **Proposed (BLF):** it keeps the helix through the gusts.
- **PX4 cascades:** the trails of both depart from the reference, more so during the gusts.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 67 | 301 | 385 |
| max\|e_p1\| [m] | 0.065 | 0.103 | 0.217 |

## 7. Model error: helix with 6 m/s wind and gusts of ±9 m/s, mass ×1.3 and inertia ×1.2 — [`helix_gusts_model_comparison.mp4`](helix_gusts_model_comparison.mp4)

**Scenario:** the same flight as video 6, but the simulated vehicle is heavier and harder to rotate than the model the
controllers assume:
- **mass:** 1.3 times the nominal value, as a load at the centre of mass, so thrust-to-weight drops from 3.5 to 2.69;
- **inertia:** 1.2 times the nominal value.

**All controllers keep their nominal parameters.** The BLF keeps the nominal mass and inertia in the control law
and the observers. The PX4 gains and its hover-thrust setting are unchanged.

**What to look for:**
- **Proposed (BLF):** its observers absorb the mass error as a constant vertical disturbance. Its error grows with
  respect to video 6, but it still tracks the helix more closely than both PX4 cascades.

| | Proposed (BLF) | PX4 (tuned) | PX4 (default) |
|---|---|---|---|
| RMS ‖e_p‖ [mm] | 118 | 245 | 373 |
| max\|e_p1\| [m] | 0.066 | 0.108 | 0.217 |

Medians of the model-error test: BLF six runs (`scripts/run_journal_blf_rows.sh`, `MEJ2_m130j120_S3`), PX4 three runs
(`scripts/run_model_error.sh`). The BLF flight of this video: 120 mm.
Nominal vehicle in the same conditions, from video 6: 67, 301 and 385 mm.

## How the videos were made

- **Flights:** `scripts/record_videos.sh <scenario>` starts a Gazebo server with an offscreen GPU camera, one PX4
  SITL instance and `scripts/video_flight.py`. The flight sequence is takeoff, settle, the scenario, brake and land.
  The timing is that of the paper flights: the mean wind is switched on after the takeoff and ramps in during the 7 s
  before the scenario.
  The Gazebo world `blf_world_video.sdf` (see `scripts/make_video_world.py`) adds the follow camera and the reference
  and trail markers through the `BlfVideoSystem` plugin. The camera frames are recorded with their simulation time.
- **Set v3:** `scripts/record_videos_v3.sh` records the BLF panel of every scenario with `VID=v3 record_videos.sh`
  (airframe 4063), links the PX4 recordings of v2 and composes the videos into `results/videos/v3/` (copied to `videos/`).
- **Composition:** `scripts/compose_video_v2.py <scenario>` synchronizes the three flights on the start of the
  scenario, read from the flight logs. It draws every frame with matplotlib (Computer Modern fonts) and encodes
  H.264, 1920×1080 at 30 fps.
- **Scenarios:** the names are those of `scripts/video_flight.py` (`s1`, `s1_scale03`, `hover_wind9`, `hover_gusts`,
  `helix_wind9`, `helix_gusts`, `helix_gusts_model`). The gust videos were recorded with `BLF_GAMP=9`.
- **Model-error video:** `record_videos.sh helix_gusts_model` selects the modified vehicle `x500_blf_tw35_m130j120`
  (`scripts/make_model_variants.py`).
