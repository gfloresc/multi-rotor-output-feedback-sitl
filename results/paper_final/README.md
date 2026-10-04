# Paper material: figures and tables of the PX4 SITL results

All runs: PX4 SITL + Gazebo, x500 with thrust-to-weight 3.5, 3 repeats, one scenario per flight, one simulation seed
per flight. Controllers:
- **Proposed (BLF)**: base configuration v2, airframe 4061 (l_p1 = 0.15 m, k2 = 0.58, sigma2 = 1.37,
  BLF_SAFE_EXT 1, tilt 70 deg), BLF_COMP 1, BLF_OF 1. **Proposed, no compensation**: the same with BLF_COMP 0.
- **PX4 (default)**, main reference: airframe 4062, factory x500 gains (none set). The only change is
  MPC_Z_VEL_MAX_DN = 3 m/s, because the default 1.5 m/s is below the descent of the helix.
- **PX4 (tuned)**, second reference: `results/px4_tuned.json` + MPC_Z_VEL_MAX_DN 3.

Metrics use the same bounds for every controller (l_p1 = 0.15 m for e_p1, paper bounds otherwise); a loss of control
is a bound ratio > 5 against the paper bounds (`scripts/campaign_metrics.py`).

## Line code (all figures)
- **Controllers:** Proposed (BLF) black dotted; PX4 (default) purple dashed; PX4 (tuned) red solid; Proposed, no
  compensation green dash-dot-dot.
- **Bounds and references:** blue dash-dot. "Design bound" is the bound used by the law (l_p1 = 0.15 m for e_p1, the
  paper bounds otherwise). "Specification" is the paper bound of e_p1, 0.097 m, in light blue with a long dash-dot.
- **No overall titles:** the 3D panels carry only the controller name; panels of different scenarios are tagged
  (a), (b), (c). The scenario goes in the caption.

All PDFs embed TrueType fonts (matplotlib pdf.fonttype = ps.fonttype = 42); pdffonts reports no Type 3 font.
Source: `paper_figures/final_v6/` (`scripts/final_figures_v6.py`), median run of 3 repeats.

Runs:
- S1: S1_base2 (BLF), S2_base2_px4_default and S2_base2_px4_tuned.
- S3: S3base2 plus S3base2_px4d; the gust sweep is S3gust.

## figures/ (all for the paper) and suggested captions
S1/S2 (disturbance scale 1.0 unless stated; Proposed (BLF), PX4 (default), PX4 (tuned)):
- `errors_pv_scale1.00.pdf`: *Tracking errors in the helix scenario with synthetic force and torque disturbances
  (scale 1.0): position error e_p (left) and velocity error e_v (right) for the proposed BLF controller, PX4 with its
  default gains and PX4 tuned; design bounds of the proposed law and specification bound on e_p1. Median of three
  runs.*
- `errors_scale1.00.pdf`: *As Fig. [errors_pv_scale1.00], with the attitude error e_Theta (right column).*
- `errors_scale0.30.pdf`: *Tracking errors e_p, e_v, e_Theta with the synthetic disturbances at scale 0.3.*
- `helix3d_scale1.00.pdf`: *3D trajectories with the disturbances at scale 1.0, one panel per controller, each with the
  reference helix.*
- `helix3d_scale0.30.pdf`: *3D trajectories at disturbance scale 0.3, one panel per controller.*
- `thrust_torque_scale1.00.pdf`: *Commanded and allocated thrust and torques at scale 1.0, one column per controller;
  shaded intervals: actuator saturation.*
- `disturbances_dv_BLF_scale1.00.pdf`: *Injected translational disturbance Delta^v and its estimate by the extended
  high-gain observer of the proposed controller (scale 1.0).*
- `disturbances_dU_BLF_scale1.00.pdf`: *Injected rotational disturbance Delta^Upsilon and its estimate (scale 1.0).*

S3 (wind along +y, lateral to the helix; all four controllers unless stated):
- `S3/hover_gusts_norm_log.pdf`: *Position error norm ‖e_p‖ (log scale) in hover under a mean wind of 6 m/s along +y
  with three 1-cosine gusts of ±3 m/s at t = 1, 2.5 and 4 s: proposed controller with and without disturbance
  compensation, PX4 default and PX4 tuned.*
- `S3/errors_hover_gusts.pdf`, `S3/errors_helix_gusts.pdf`: *Tracking errors under a mean wind of 6 m/s along +y with
  gusts of ±3 m/s, in hover and along the helix.*
- `S3/errors_helix_9ms.pdf`: *Tracking errors along the helix under a constant wind of 9 m/s along +y.*
- `S3/helix3d_wind_9ms.pdf`, `S3/helix3d_wind_gusts.pdf`: *3D trajectories along the helix under a wind of 9 m/s and of
  6 m/s + gusts of ±3 m/s along +y; one panel per controller.*
- `S3/dvhat_vs_wind.pdf`: *Estimated disturbance Delta^v of the proposed controller against the aerodynamic
  acceleration applied by the wind model: (a) hover, 6 m/s + gusts of ±3 m/s; (b) helix, 9 m/s; (c) helix, 6 m/s +
  gusts of ±3 m/s.*
- `S3/rms_vs_gust.pdf`: *RMS of ‖e_p‖ (t in (1, 6] s) against the gust amplitude, mean wind 6 m/s along +y:
  (a) hover, (b) helix. Markers: median of three runs; bars: min–max. Hollow markers: mean wind 9 m/s with gusts of
  ±6 m/s. No gain was retuned, and no run lost control.*
- `S3/rms_vs_model.pdf`: *RMS of ‖e_p‖ against the vehicle model error; the controllers keep their nominal parameters.
  (a) Hover and (b) helix, both under 6 m/s + gusts of ±9 m/s; (c) helix with the synthetic disturbances at scale 1.0.
  The vehicle has 0.8 or 1.3 times the nominal mass m (a load at the centre of mass) or inertia J. Markers: median of
  three runs; bars: min–max; controllers offset horizontally within each vehicle category.* Panel (c) leaves out the
  0.8 m vehicle, and the nominal points are the main-campaign runs (see "Model-error test").

## tables/ (all for the paper) and suggested captions
Compact tables in `tables/v2/` use medians of 3 runs, with controllers as columns. The script is
`scripts/paper_tables_v2.py`, except for table_model, which comes from `scripts/model_error_report.py`.
Width in one IEEEtran column (252 pt), checked in `tables/v2/check_tables.tex` (IEEEtran, booktabs, T1 Times,
compiled with tectonic 0.15):

| table | width at `\footnotesize` | float |
|---|---|---|
| table_S1 | 234 pt | `table` |
| table_wind | 240 pt | `table` |
| table_model | 281 pt | `table*` |

- **Why table_model needs `table*`:** splitting it into wind and S1 does not help. The S1 part fits (249 pt), but the
  wind part does not: 256.5 pt, and 281 pt with the Dv_hat_3 rows.
- **Usage:** `\begin{table}[!t]\centering\footnotesize\caption{...}\input{tables/v2/table_S1}\end{table}`, and
  the same with `table*` for table_model.

Compact tables:
- `v2/table_S1.tex`: *Helix tracking with the synthetic force and torque disturbances at scales 1.0 and 0.3: RMS of the
  position error norm over t in (1, 6] s, worst ratio between the peak error and its design bound over the nine error
  components (bold > 1), peak longitudinal error max|e_p1| (bold: above the specification of 0.097 m) and share of
  time with actuator saturation. Median of three runs; no run lost control.*
- `v2/table_wind.tex`: *Robustness to wind along +y (lateral to the helix): RMS of the position error norm [mm] / peak
  longitudinal error max|e_p1| [m] (bold: above the specification of 0.097 m) in hover and along the helix, for
  constant winds and for a mean wind with three 1-cosine gusts (+A, -A, +A at t = 1, 2.5 and 4 s; "6 + ±A": mean
  6 m/s, amplitude A). Last row of each block: range over the cases of the share of time with actuator saturation [%].
  Median of three runs; no gain retuned between cases; no run lost control.*
- `v2/table_model.tex`: *Robustness to model error: the simulated vehicle has 0.8 or 1.3 times the nominal mass m (a
  load at the centre of mass; thrust-to-weight 4.37 and 2.69) and/or 0.8 or 1.2 times the nominal inertia J, while
  every controller keeps its nominal parameters. Cells: RMS of the position error norm [mm] / max|e_p1| [m] (bold:
  above the specification of 0.097 m), median of three runs; last row of each block: range of the share of time with
  actuator saturation. Bottom: shift of the mean vertical disturbance estimate in hover from the nominal vehicle,
  against the value g(k_m − 1) that absorbs a mass factor k_m. No run lost control.* The S1 block leaves out the
  0.8 m vehicle, and the nominal rows equal those of table_wind (6 + ±9) and table_S1 (scale 1.0).

Full tables (median [min, max], losses, all metrics; `scripts/paper_final_tables.py` and `model_error_report.py`):
- `table_S1_S2.tex`: *Helix with synthetic disturbances, scales 1.0 and 0.3: RMS ‖e_p‖ median [min, max], worst bound
  ratio median (max), losses of control, actuator saturation and max|e_p1| median (max), three runs per controller.*
- `table_S3.tex`: *Wind along +y, hover and helix, constant 3, 6 and 9 m/s and 6 m/s with gusts of ±3 m/s: same
  metrics.*
- `table_gust_sweep.tex`: *Gust sweep, mean 6 m/s with gusts of ±3, ±6 and ±9 m/s and mean 9 m/s with gusts of
  ±6 m/s: RMS ‖e_p‖, max|e_p1| (bold above 0.097 m) and actuator saturation; no losses in 96 runs.*
- `table_model_full.tex`: *Model-error test, all metrics per scenario and vehicle; bottom: mean of the vertical
  disturbance estimate in hover against the value that absorbs the mass error.* It leaves out S1 with the 0.8 m
  vehicle.

## Model-error test (vehicle changed, controllers nominal; `scripts/run_model_error.sh`, `scripts/model_error_report.py`)
The Gazebo vehicle changes (`scripts/make_model_variants.py`) and every controller keeps its nominal parameters: the
BLF keeps its nominal m and J in the law and the observers; PX4 default and PX4 tuned are unchanged, MPC_THR_HOVER
included.
- **Mass:** added or removed as a load at the centre of mass, so the inertia does not change.
- **Inertia:** the composite inertia about the CoM is scaled; geometry and rotors are unchanged.

| vehicle | mass [kg] | inertia (xx, yy, zz) [kg m²] | thrust-to-weight |
|---|---|---|---|
| nominal | 2.064 | 0.0238, 0.0239, 0.0440 | 3.50 |
| 0.8 m | 1.651 | nominal | 4.37 |
| 1.3 m | 2.684 | nominal | 2.69 |
| 0.8 J | nominal | 0.0191, 0.0192, 0.0352 | 3.50 |
| 1.2 J | nominal | 0.0286, 0.0287, 0.0528 | 3.50 |
| 1.3 m, 1.2 J | 2.684 | 0.0286, 0.0287, 0.0528 | 2.69 |

Scenarios: hover and helix with 6 m/s + gusts of ±9 m/s, and S1 at scale 1.0. Each cell has 3 runs.
- **Nominal rows and points** (table_model, table_model_full, rms_vs_model): the runs of the main campaign.
  - Wind: the gust sweep S3gust at 6 m/s + gusts of ±9 m/s.
  - S1: S1_base2 and S2_base2_px4_{default,tuned} at scale 1.0.
  - So the nominal values match table_wind and table_S1 exactly. The Dv_hat_3 shift also uses these runs as its
    reference.
- **Modified vehicles:** the ME_<case>_* runs, with the same seeds for all of them.
- **ME_nominal_* re-flight:** 36 flights with the same protocol, kept in `results/` but not used. Its values differ
  from the main campaign only by seed; for example, the BLF in S1 gives 220 mm against 188 mm, within the run-to-run
  spread.
- **Total:** 216 flights.

**S1 with the 0.8 m vehicle is left out of every paper table and figure.** The injected S1 wrench is the nominal one
(force m_nom·Δv, torque J_nom·ΔΥ), so the lighter vehicle takes 1.25 times the nominal disturbance acceleration. In
that case 1 of 3 runs lost control, both for the BLF and for the BLF without compensation. The data stay in
`results/model_error/` (`model_error_table.md/.csv`, `dvhat3_bias.json`, `variants.json`) and in `results/ME_m080_S1_*`.

## Videos (`videos/` at the repository root, see its README)
`s1_comparison.mp4` (S1, scale 1.0), `hover_gusts_comparison.mp4` and `helix_gusts_comparison.mp4` (6 m/s + gusts of
±9 m/s): Proposed (BLF) | PX4 (tuned) | PX4 (default), one real-time flight per panel (seed 70001).
