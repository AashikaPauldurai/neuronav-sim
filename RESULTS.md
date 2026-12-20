# NeuroNav results (simulation)

All results are simulation results. Sensor noise values are datasheet-style assumptions, not measurements. The idler wheel is modelled (true motion plus 1 percent scale error and tick quantisation). Rules and data splits were written in README.md before running.

## v1: confidence plus slip detection (trials 0-99, tag v1)

| Version | Error per metre | Distance done (of 18 m) | Time with error > 0.5 m |
|---|---|---|---|
| IMU-only | 0.1081 +/- 0.0093 | 16.3 | 0.343 |
| EKF | 0.1081 +/- 0.0093 | 16.3 | 0.343 |
| NeuroNav v1 | 0.0745 +/- 0.0055 | 12.8 | 0.321 |

NeuroNav v1 final error exceeded 0.5 m in 97 of 100 trials, and part of its lower error per metre comes from stopping early.

Calibration (fraction of time error < 0.5 m): plain EKF reported confidence 1.000 but was right 0.630 of the time. NeuroNav v1: reported 0.990 -> 0.965, 0.698 -> 0.316, 0.498 -> 0.111, 0.399 -> 0.002. Confidence ranks risk correctly but is overconfident below 0.8.

## v2: idler wheel plus slip-scale state (development trials 100-199)

Half of the trials have slip onset, half have steady slip from the start. Rerun and confirmed identical to the first run.

| Version | Mean final error (m) | Time with error > 0.5 m | Mean distance (m) | Trials above 0.5 m |
|---|---|---|---|---|
| Plain EKF | 2.773 | 0.601 | 15.2 | 100 of 100 |
| v1 NeuroNav | 2.343 | 0.590 | 13.5 | 98 of 100 |
| v2 | 0.143 | 0.000 | 15.2 | 0 of 100 |

v2 never slowed or stopped, so the gain comes from the slip estimate, not from the behaviour logic. Worst v2 trial: 0.46 m.

Files: results/dev_100_199.txt

## v2 idler sensitivity (trials 100-199)

| Condition | Mean final error (m) | Trials above 0.5 m | Confidence |
|---|---|---|---|
| Baseline | 0.143 | 0 of 100 | 1.000 |
| Extra +3% idler scale error | 0.446 | 39 of 100 | 1.000 |
| Extra +5% idler scale error | 0.750 | 88 of 100 | 1.000 |
| Idler fault (reads 20% low) | 1.479 | 99 of 100 | 1.000 |

v2 is confidently wrong when its idler is wrong. Landmarks with a consistency check are planned, not built. The raw output file for this table has not been saved yet.

## Webots demo (injected slip, modelled idler)

One run, slip 0.8 from 20 s. True distance 4.997 m, encoder-only error 0.991 m, v2 error 0.019 m, k at the end 0.785. The wheels are really slowed and the encoders keep reporting full speed. This is injected slip, not friction. Single run, not statistics.

## v2 final set (trials 200-299, run once, simulation)

Idler healthy. v1: final error above 0.5 m in 100 of 100 trials, time with error above 0.5 m 0.591 +/- 0.054, distance 13.5 m. v2: 0 of 100 trials, time 0.000, distance 15.4 m. Paired difference -0.591 +/- 0.054. v2 confidence stayed at 1.000 in all samples, so v2 calibration is untested. This set is now used up.

Idler-freeze test (dev trials 100-199): see README for the exact wording. v2 confidence did not drop after the idler froze, and 93 percent of post-failure high-confidence samples had error above 0.5 m.

## Status

v2 final set is done. Landmarks (v3) are planned, not built, and will get a new final set. No hardware tests. Straight tunnel only. Unexplained: a 0.027 m v2 error with zero noise.

Idler-freeze test: the README quotes figures (93 percent of post-failure high-confidence samples had error above 0.5 m), but the script and raw output were not found in the repository, so these figures are not reproduced and should not be quoted. The saved idler sensitivity table above supports the same conclusion: v2 confidence stays at 1.000 when the idler is wrong.
