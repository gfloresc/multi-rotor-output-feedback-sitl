# Comparison videos v2 (MP4 outside git)

`s1_comparison.mp4`, `hover_gusts_comparison.mp4`, `helix_gusts_comparison.mp4`: three panels side by side,
Proposed (BLF) | PX4 (tuned) | PX4 (default); 1920x1080, 30 fps; a 3 s title card (scenario and conditions), then
scenario time -1 s to 8.5 s in real time. Only the controller name (small, upper-left corner) is drawn over the scene.
Under each panel, ||e_p|| of that run drawn live, with the same axes in the three panels (linear for the helices,
logarithmic for hover). All text is Computer Modern (matplotlib cmr10 + mathtext cm, the plotting style of
the paper's Python simulation: full box, ticks inward, fine dotted grid, framed legend, units).

- s1: S1 helix with the synthetic disturbances, scale 1.0 (as the v1 video).
- hover_gusts: hover, mean wind 6 m/s toward +y (east) with 1-cosine gusts of +9, -9, +9 m/s at t = 1, 2.5, 4 s.
- helix_gusts: S1 helix without synthetic disturbances, same wind as hover_gusts.

Gust amplitude +-9 m/s: the most intense 6 m/s profile of the gust sweep (results/gust_sweep/) with no loss for any
of the four controllers (no profile of the sweep had a loss).

Controllers: BLF = base configuration v2 (airframe 4061: l_p1 = 0.15 m, k2 = 0.58, sigma2 = 1.37, BLF_SAFE_EXT 1);
PX4 (default) = factory PX4 gains of the x500 (airframe 4062 sets none) with only MPC_Z_VEL_MAX_DN = 3 m/s (the
default 1.5 m/s is below the descent of the helix); PX4 (tuned) = results/px4_tuned.json + MPC_Z_VEL_MAX_DN 3.
One new flight per panel, simulation seed 70001, real time (not the median runs of the sweep).

Reproduce: `VID=v2 scripts/record_videos.sh s1`, `VID=v2 BLF_GAMP=9 scripts/record_videos.sh hover_gusts` (idem
helix_gusts), then `scripts/compose_video_v2.py s1`, `scripts/compose_video_v2.py hover_gusts --gamp 9` (idem
helix_gusts). World: `scripts/make_video_world.py v2` (same view direction as v1, closer: camera 2.6 m from the
vehicle instead of 4.4 m; orange trail of 700 spheres every 20 ms, restarted at the scenario start, i.e. the whole
scenario without the takeoff).
