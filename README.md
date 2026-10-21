# PX4 SITL implementation of the BLF output-feedback controller

Paper, supplementary material and Simulink simulations: [gfloresc/multi-rotor-output-feedback](https://github.com/gfloresc/multi-rotor-output-feedback).

This repository holds the PX4 software-in-the-loop (SITL) implementation and evaluation of the controller of the
journal paper *"Output-Feedback Control of Multi-Rotor Vehicles with Predefined Error Bounds Under Large
Disturbances: Theory and PX4 Software-in-the-Loop Validation"*, an extension of the CDC 2025 paper *"Robust Output
Feedback Control with Predefined State Boundaries for Multi-Rotor Systems"*
([doi:10.1109/CDC57313.2025.11312294](https://doi.org/10.1109/CDC57313.2025.11312294)):
- barrier Lyapunov function (BLF) position and attitude control, with the velocity bound enforced through a barrier on
  the mismatch between the actual and the virtual velocity (journal version, airframe 4063);
- exact transformation of the attitude dynamics in Euler coordinates and a command filter for the desired attitude;
- extended high-gain observers (output feedback): only position and attitude are measured.

The manuscript is in [`paper/OFQ_journal.pdf`](paper/OFQ_journal.pdf). The scripts write the figures and tables of
Sec. V under `results/`; they are not tracked here.

The controller runs as a PX4 module on a simulated x500 quadrotor in Gazebo, and it is compared with the standard
PX4 multicopter cascade, both with its factory gains and with tuned gains.

## Contents

| folder | content |
|---|---|
| `px4/blf_control/` | the PX4 module (controller, observers, reference and disturbance generators, parameters) |
| `px4/msg/` | uORB messages of the module (`blf_debug`, `blf_wrench`, `blf_aero`) |
| `px4/airframes/` | SITL airframes 4060–4063 and the start-up script `rc.mc_blf_apps` |
| `gazebo/plugins/` | Gazebo plugins `BlfWrenchSystem` (disturbance wrench and wind model) and `BlfVideoSystem` (videos) |
| `gazebo/models/`, `gazebo/worlds/` | x500 models (thrust-to-weight 1.69 and 3.5, model-error variants) and worlds |
| `scripts/` | flight scripts, campaigns, metrics, figures, tables and videos (Python 3, bash) |
| `sim_host/` | host simulator: the module's `BlfCore.cpp` on the ideal model of the paper (Sec. V-D) |
| `results/xi_tune/xi_final_gains.json` | BLF gains of the journal version (airframe 4063) |
| `results/*.json` | BLF gains of the CDC version (airframe 4061), PX4 tuned and PX4 factory gains |
| `results/journal_ideal/blf_params_4063.txt` | module parameters used by the ideal-model check (`journal_ideal.py`) |
| `paper/OFQ_journal.pdf` | the journal paper (manuscript) |
| `videos/` | comparison videos (MP4): Proposed (BLF) vs PX4 (tuned) vs PX4 (default), see [Videos](#videos) |

The folders `px4/` and `gazebo/` are copies for reading. The buildable code lives in the PX4 fork below; everything under `px4/` and
`gazebo/` is identical to it.

## PX4 fork

The module is built from a fork of PX4-Autopilot, on the branch `blf-output-feedback`, based on PX4 v1.17.0. Its
Gazebo models and worlds live in a fork of PX4-gazebo-models, which the fork includes as the submodule
`Tools/simulation/gz`. Both forks are private, so cloning needs a GitHub account with access (for example after
`gh auth login`).

```bash
git clone --branch blf-output-feedback --recurse-submodules https://github.com/gfloresc/PX4-Autopilot.git
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh        # PX4 dependencies, once (see the PX4 documentation)
make px4_sitl_default               # builds PX4, the blf_control module and the Gazebo plugins
```

`./setup.sh` does the same: it clones the fork into `PX4-Autopilot/` at the root of this repository, where the
scripts look for it, and builds it. Otherwise set `PX4_DIR` to an existing checkout.

Changes of the fork with respect to v1.17.0:
- the `blf_control` module and its messages;
- airframes 4060–4063, the vehicle types `mc_blf` and `mc_blf_px4`, and a logger poll topic per airframe;
- in `gz_bridge`, forwarding of the disturbance wrench, wind and visualization data, odometry noise and a
  simulation seed;
- the two Gazebo plugins;
- the models and worlds, in the submodule.

## Requirements

Tested on:
- Ubuntu 22.04;
- Gazebo Harmonic (gz-sim 8), including its Python bindings `gz.transport13` and `gz.msgs10`, which are needed only
  for the videos;
- Python 3.10, with the packages in `requirements.txt` (`pip install -r requirements.txt`).

## Airframes

- **4060:** x500_blf, thrust-to-weight 1.69, GPS/barometer/magnetometer EKF2, flown by `blf_control`.
- **4061:** x500_blf_tw35, thrust-to-weight 3.5, motion-capture-like external vision, flown by `blf_control` with the
  law of the CDC version.
- **4063:** the 4061 vehicle flown by `blf_control` with the barrier on the velocity mismatch (journal version). This
  is the configuration of the journal results, with the gains `results/xi_tune/xi_final_gains.json`.
- **4062:** the 4061 vehicle flown by the standard PX4 cascade. `blf_control` only provides the reference, the
  disturbance and the logs.

## Running

The scripts start one or more headless PX4 + Gazebo instances (`scripts/sitl_multi.sh`) and fly the scenarios
through MAVLink in Offboard mode:
- **S1:** helix with synthetic force and torque disturbances;
- **S2:** the same scenario flown by the PX4 cascade;
- **S3:** hover and helix under wind and gusts.

Examples:
```bash
cd scripts
# S1, BLF journal version (with and without disturbance compensation), scale 1.0, 3 repeats
BLF_AIRFRAME=4063 python3 run_S1.py --gains ../results/xi_tune/xi_final_gains.json --scale 1.0 --reps 3 \
    --variants 11,01 --batch 1
# S1, BLF CDC version
BLF_AIRFRAME=4061 python3 run_S1.py --gains ../results/final_gains_tw35_v2.json --scale 1.0 --reps 3 \
    --variants 11,01 --batch 1 --param BLF_TILT_MEASYAW=0
# S2, PX4 factory gains (only MPC_Z_VEL_MAX_DN = 3 m/s), scale 1.0
BLF_AIRFRAME=4062 python3 run_S1.py --gains ../results/px4_factory.json --scale 1.0 --reps 3 --variants 11 \
    --batch 1 --param MPC_Z_VEL_MAX_DN=3.0 --label "PX4 default"
# S3, gust sweep (4 controllers, hover and helix)
python3 run_S3.py --single --reps 3 --winds '6 m/s + gusts +-3;6 m/s + gusts +-6;6 m/s + gusts +-9;9 m/s + gusts +-6'
# model-error test (vehicle mass and inertia changed in Gazebo, controllers nominal)
python3 make_model_variants.py && ./run_model_error.sh
```

Journal campaign (6 runs per BLF cell): `run_journal_campaign.sh` (S1, S2, S3 and gust sweep, all controllers),
`run_journal_s1_more.sh` and `run_journal_blf_rows.sh` (BLF rows with the final gains, model-error test included).
Both wait until the host is free of other heavy jobs (`sitl_guard.sh`), since SITL faster than real time degrades
silently under CPU load.

The figures and tables come from:
- journal version: `journal_figures.py` (Sec. V), `journal_checks.py` (a-posteriori checks of Theorem 1),
  `journal_ideal.py` (ideal model, builds `sim_host/blf_sim`), `bound_exit_report.py`;
- CDC version: `final_figures_v6.py`, `paper_tables_v2.py`, `paper_final_tables.py`, `gust_sweep_report.py` and
  `model_error_report.py`.

The videos come from `record_videos.sh`, `record_videos_v3.sh` and `compose_video_v2.py` (see `videos/README.md`).

Notes:
- **CPU pinning:** `sitl_multi.sh` pins every instance to two physical cores of the development machine
  (instances 1–4). Adapt the `CPUS` line to another CPU.
- **Flight data:** the flight logs (ULog) and the per-run JSON files are not included, since they total tens of GB.
  The scripts write them under `logs/` and `results/`.

## Videos

The videos show, side by side, Proposed (BLF, journal version, airframe 4063), PX4 (tuned) and PX4 (default) flying
the same scenario, with the position error norm drawn live under each panel. [`videos/README.md`](videos/README.md) describes each video, what
to look for and the main results.

| video | scenario |
|---|---|
| [`s1_comparison.mp4`](videos/s1_comparison.mp4) | S1 helix with synthetic force and torque disturbances, scale 1.0 |
| [`s1_scale03_comparison.mp4`](videos/s1_scale03_comparison.mp4) | S1 helix with synthetic disturbances, scale 0.3 |
| [`hover_wind9_comparison.mp4`](videos/hover_wind9_comparison.mp4) | hover, constant wind 9 m/s |
| [`hover_gusts_comparison.mp4`](videos/hover_gusts_comparison.mp4) | hover, wind 6 m/s + 1-cosine gusts of ±9 m/s |
| [`helix_wind9_comparison.mp4`](videos/helix_wind9_comparison.mp4) | helix, constant wind 9 m/s |
| [`helix_gusts_comparison.mp4`](videos/helix_gusts_comparison.mp4) | helix, wind 6 m/s + gusts of ±9 m/s |
| [`helix_gusts_model_comparison.mp4`](videos/helix_gusts_model_comparison.mp4) | model error: helix, wind 6 m/s + gusts of ±9 m/s, vehicle mass ×1.3 and inertia ×1.2, controllers nominal |

## Contact

Gerardo Flores, [gerardo.flores@tamiu.edu](mailto:gerardo.flores@tamiu.edu)
