# Gust-intensity sweep (S3gust): hover and helix, wind toward +y, 3 repetitions, no gain retuned

PX4 default: factory gains of the x500 (airframe 4062 sets none) except MPC_Z_VEL_MAX_DN = 3 m/s (default 1.5 m/s, below the descent of the helix). PX4 tuned: results/px4_tuned.json + MPC_Z_VEL_MAX_DN 3.

RMS |e_p| over (1, 6] s: median [min, max] of 3 runs; max ‖e_p‖ over [0, 6] s and over (1, 6] s: median (max) (for the helix the max over [0, 6] s is the initial offset of 0.6 m between the hover point and the start of the helix reference). max|e_p1| against the paper bound 0.097 m: median (max) and runs above it. Loss: bound ratio > 5 w.r.t. the paper bounds ([0, 6] s or whole segment). Saturation: share of [0, 6] s with actuator (torque) saturation, max of 3 runs. Tilt: max over the segment.


## hover

| wind | controller | RMS [mm] | max ‖e_p‖ [0, 6] s [mm] | max ‖e_p‖ (1, 6] s [mm] | max\|e_p1\| [m] | runs > 0.097 | losses | sat act (tq) [%] | max tilt [deg] |
|---|---|---|---|---|---|---|---|---|---|
| 6 m/s + gusts ±3 | Proposed (BLF) | 8 [8, 8] | 16 (16) | 16 (16) | 0.001 (0.002) | 0/3 | 0/3 | 0.0 (0.0) | 11 |
| 6 m/s + gusts ±3 | Proposed, no compensation | 281 [281, 282] | 340 (340) | 340 (340) | 0.004 (0.004) | 0/3 | 0/3 | 0.0 (0.0) | 9 |
| 6 m/s + gusts ±3 | PX4 (default) | 141 [141, 141] | 254 (255) | 254 (255) | 0.003 (0.004) | 0/3 | 0/3 | 0.0 (0.0) | 8 |
| 6 m/s + gusts ±3 | PX4 (tuned) | 289 [287, 289] | 320 (321) | 320 (321) | 0.003 (0.003) | 0/3 | 0/3 | 0.0 (0.0) | 9 |
| 6 m/s + gusts ±6 | Proposed (BLF) | 15 [15, 16] | 32 (33) | 32 (33) | 0.001 (0.001) | 0/3 | 0/3 | 0.0 (0.0) | 18 |
| 6 m/s + gusts ±6 | Proposed, no compensation | 309 [308, 310] | 425 (426) | 425 (426) | 0.004 (0.004) | 0/3 | 0/3 | 0.0 (0.0) | 14 |
| 6 m/s + gusts ±6 | PX4 (default) | 223 [223, 224] | 424 (426) | 424 (426) | 0.006 (0.006) | 0/3 | 0/3 | 0.0 (0.0) | 12 |
| 6 m/s + gusts ±6 | PX4 (tuned) | 313 [313, 316] | 373 (374) | 373 (374) | 0.003 (0.003) | 0/3 | 0/3 | 0.0 (0.0) | 14 |
| 6 m/s + gusts ±9 | Proposed (BLF) | 23 [23, 23] | 50 (51) | 50 (51) | 0.001 (0.001) | 0/3 | 0/3 | 0.0 (0.0) | 25 |
| 6 m/s + gusts ±9 | Proposed, no compensation | 346 [346, 347] | 520 (521) | 520 (521) | 0.005 (0.006) | 0/3 | 0/3 | 0.0 (0.0) | 19 |
| 6 m/s + gusts ±9 | PX4 (default) | 318 [317, 318] | 621 (622) | 621 (622) | 0.006 (0.007) | 0/3 | 0/3 | 0.0 (0.0) | 15 |
| 6 m/s + gusts ±9 | PX4 (tuned) | 348 [344, 351] | 436 (436) | 436 (436) | 0.003 (0.004) | 0/3 | 0/3 | 0.0 (0.0) | 19 |
| 9 m/s + gusts ±6 | Proposed (BLF) | 19 [18, 19] | 37 (37) | 37 (37) | 0.001 (0.001) | 0/3 | 0/3 | 0.3 (0.3) | 24 |
| 9 m/s + gusts ±6 | Proposed, no compensation | 552 [551, 552] | 704 (704) | 704 (704) | 0.005 (0.005) | 0/3 | 0/3 | 0.0 (0.0) | 19 |
| 9 m/s + gusts ±6 | PX4 (default) | 323 [323, 323] | 595 (596) | 595 (596) | 0.004 (0.004) | 0/3 | 0/3 | 0.0 (0.0) | 17 |
| 9 m/s + gusts ±6 | PX4 (tuned) | 543 [542, 543] | 614 (615) | 614 (615) | 0.002 (0.002) | 0/3 | 0/3 | 0.0 (0.0) | 19 |

## helix

| wind | controller | RMS [mm] | max ‖e_p‖ [0, 6] s [mm] | max ‖e_p‖ (1, 6] s [mm] | max\|e_p1\| [m] | runs > 0.097 | losses | sat act (tq) [%] | max tilt [deg] |
|---|---|---|---|---|---|---|---|---|---|
| 6 m/s + gusts ±3 | Proposed (BLF) | 59 [59, 64] | 600 (600) | 141 (161) | 0.057 (0.059) | 0/3 | 0/3 | 31.1 (31.1) | 43 |
| 6 m/s + gusts ±3 | Proposed, no compensation | 242 [242, 251] | 617 (617) | 330 (340) | 0.058 (0.059) | 0/3 | 0/3 | 15.9 (15.9) | 41 |
| 6 m/s + gusts ±3 | PX4 (default) | 271 [268, 273] | 628 (628) | 514 (520) | 0.219 (0.219) | 3/3 | 0/3 | 0.0 (0.0) | 25 |
| 6 m/s + gusts ±3 | PX4 (tuned) | 226 [220, 240] | 629 (630) | 346 (347) | 0.103 (0.104) | 3/3 | 0/3 | 7.3 (7.3) | 35 |
| 6 m/s + gusts ±6 | Proposed (BLF) | 64 [61, 69] | 600 (600) | 147 (156) | 0.056 (0.056) | 0/3 | 0/3 | 27.2 (27.2) | 48 |
| 6 m/s + gusts ±6 | Proposed, no compensation | 279 [254, 280] | 617 (620) | 435 (439) | 0.058 (0.059) | 0/3 | 0/3 | 13.3 (13.3) | 42 |
| 6 m/s + gusts ±6 | PX4 (default) | 314 [306, 320] | 668 (675) | 668 (675) | 0.215 (0.217) | 3/3 | 0/3 | 0.0 (0.0) | 27 |
| 6 m/s + gusts ±6 | PX4 (tuned) | 242 [238, 253] | 631 (632) | 348 (355) | 0.105 (0.107) | 3/3 | 0/3 | 6.9 (6.9) | 35 |
| 6 m/s + gusts ±9 | Proposed (BLF) | 62 [61, 68] | 600 (600) | 147 (149) | 0.058 (0.058) | 0/3 | 0/3 | 27.9 (27.9) | 52 |
| 6 m/s + gusts ±9 | Proposed, no compensation | 319 [296, 330] | 618 (618) | 554 (576) | 0.059 (0.059) | 0/3 | 0/3 | 15.8 (15.8) | 42 |
| 6 m/s + gusts ±9 | PX4 (default) | 393 [382, 397] | 765 (766) | 765 (766) | 0.218 (0.219) | 3/3 | 0/3 | 0.0 (0.0) | 30 |
| 6 m/s + gusts ±9 | PX4 (tuned) | 297 [293, 298] | 630 (635) | 403 (435) | 0.103 (0.105) | 3/3 | 0/3 | 6.9 (6.9) | 39 |
| 9 m/s + gusts ±6 | Proposed (BLF) | 64 [63, 69] | 600 (600) | 156 (163) | 0.057 (0.058) | 0/3 | 0/3 | 23.0 (23.0) | 52 |
| 9 m/s + gusts ±6 | Proposed, no compensation | 470 [459, 471] | 702 (703) | 679 (681) | 0.059 (0.060) | 0/3 | 0/3 | 13.7 (13.7) | 46 |
| 9 m/s + gusts ±6 | PX4 (default) | 343 [338, 352] | 755 (796) | 755 (796) | 0.216 (0.218) | 3/3 | 0/3 | 0.0 (0.0) | 32 |
| 9 m/s + gusts ±6 | PX4 (tuned) | 483 [480, 484] | 743 (746) | 610 (612) | 0.104 (0.104) | 3/3 | 0/3 | 6.6 (6.6) | 39 |

## Video intensity (most intense 6 m/s profile with no loss for any controller)

- hover: 6 m/s + gusts +-9 (no loss: 6 m/s + gusts +-3, 6 m/s + gusts +-6, 6 m/s + gusts +-9; 9 m/s + ±6 without loss: True)
- helix: 6 m/s + gusts +-9 (no loss: 6 m/s + gusts +-3, 6 m/s + gusts +-6, 6 m/s + gusts +-9; 9 m/s + ±6 without loss: True)
