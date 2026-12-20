# NeuroNav simulation

Research question:
Can a robot's own confidence reliably predict when its position is wrong,
and does acting on that confidence reduce error?

Hypothesis:
Low confidence will coincide with high position error, and slowing or
correcting at low confidence will reduce error per metre travelled.

Definition (fixed before running experiments):
A position is "truly wrong" if its error is above 0.5 m.

Scope: 2D, flat floor, simulation only.
## Rules fixed before the 100-trial experiments

Confidence = probability that error < 0.5 m from the filter covariance (cautious: larger of Pxx, Pyy).
Slip rule: onset only, 5 sigma over 0.5 s; after a flag, extra along-track std = 0.1 x distance since the flag.
Detector input = accelerometer minus commanded acceleration (stops self-triggered flags when slowing).
Behaviour: confidence >= 0.8 normal, 0.4 to 0.8 half speed, below 0.4 stop.
Steady slip from the start is not detectable. Detection at half speed was 14 of 20. Landmarks are future work.
All results are simulation results.

IMU-only baseline uses bias estimated from the first 5 s. Primary metric = error per metre travelled, with distance completed. Secondary = fraction of time error > 0.5 m. Trials 0 to 9 were used only to check the script. The 100-trial run uses trials 0 to 99. Slip range 0.7 to 0.9, thresholds and the 10 percent rule are not changed after seeing results.

## Version 2 design (written BEFORE any v2 code)
v1 is frozen: trials 0-99, results/trials_v1.csv, results/calibration_v1.png, git tag v1.
v1 finding: with side-wall ToF only, nothing observes progress along the tunnel, so slip error is invisible, confidence is late and miscalibrated below 0.8, and stop is a dead end.
v2 changes: (1) encoder scale factor (slip) as an EKF state; (2) a second speed source that does not drive (idler wheel encoder) so steady slip is observable; (3) landmarks as absolute along-track fixes; (4) behaviour ladder: slow, tag findings low-confidence, seek a landmark, stop only as a last resort.
Data sets: development = trials 100-199 (tuning allowed); final = trials 200-299 (run once, no tuning). Trials 0-99 are never used for tuning.
Scenarios for development and final sets: even trial numbers = slip onset at a random time (15-45 s); odd trial numbers = steady slip from t=0; slip level 0.7-0.9 in both. v1 is re-run on the same scenarios for a fair comparison.
Primary metrics on the final set: share of time with error > 0.5 m; distance completed; share of trials with final error > 0.5 m. Calibration: gap between reported confidence and the observed fraction right, in each bin with at least 200 samples.
Success rule: v2 counts as better only if the paired 95 percent interval for share of time with error > 0.5 m excludes zero in v2's favour on the final set, and v2 completes no more than 10 percent less distance than v1. Otherwise we report that v2 did not help.
Everything is simulation. Idler-wheel noise values and landmark positions are assumptions, chosen before running the development set.

Clarification written before the development run: v1 in the success rule means the full frozen v1 NeuroNav (EKF + slip logic + behaviour). The plain v1 EKF is reported as an extra row. The v2 smoke test uses development trials 100-109 only.

Idler-failure test (written BEFORE running it, dev trials 100-199 only): in every trial, the idler fails at a random time between 20 and 40 s by freezing (reads zero from then on). Success for v2 confidence = in the 5 s after failure, mean confidence is lower than before failure, and the fraction of samples with error > 0.5 m while confidence >= 0.8 is reported. If confidence does not drop, we report that v2 is confidently wrong when the idler fails. No change to v2 after seeing this result. The final set 200-299 is run once after this test.

Final run (written BEFORE running it): trials 200-299, run once, no code or threshold changes after seeing results. Idler healthy (no failure injected), as in the success rule. Reported: v1 and v2 share of time with error > 0.5 m (paired 95 percent interval), distance completed, share of trials with final error > 0.5 m, calibration table. The idler-failure result on dev trials is reported alongside as a limitation.

Final result (trials 200-299, idler healthy, simulation): final error > 0.5 m: v1 100 of 100, v2 0 of 100. Time with error > 0.5 m: v1 0.591 +/- 0.054, v2 0.000. Paired difference -0.591 +/- 0.054. Distance: v1 13.5 m, v2 15.4 m. v2 confidence stayed at 1.000 in all samples, so calibration is untested for v2. Idler-freeze test (dev trials 100-199): confidence did not drop in 0 of 100 trials; 93 percent of post-failure high-confidence samples had error > 0.5 m.

Planned before running: idler sensitivity test on development trials 100-199: idler scale error 1, 3 and 5 percent, plus an idler fault (reads 20 percent low from a random time). Reported: final error and whether confidence falls when the idler fails. Not tuned on the final set.

Development finding (100 trials, 100-199): v2 final error 0.143 m with a 1 percent idler; with extra +3 percent 0.446 m (39 of 100 above 0.5 m), +5 percent 0.750 m (88 of 100), idler fault 1.479 m (99 of 100). v2 confidence stayed at 1.000 in all conditions, so v2 is confidently wrong when its only slip-free speed source is wrong.
Planned before building: landmarks (known along-track positions, ToF-detectable, fix noise 0.05 m) with an innovation check that lowers confidence when a fix disagrees with the estimate. Test on development trials 100-199 in the baseline and idler-fault conditions; report final error, share of trials above 0.5 m, and whether confidence falls when the fault is present. The final set (200-299) will be run once and will report both the baseline and the idler-fault conditions.

Note (added later): the idler-freeze figures quoted above (93 percent of post-failure high-confidence samples had error > 0.5 m) could not be reproduced, because the script and raw output are not in the repository. Do not quote them. The saved idler sensitivity table (results/idler_sensitivity.txt) supports the same conclusion: v2 confidence stays at 1.000 when the idler is wrong.

v3 rule (written before building): landmarks and the innovation check are tuned on development trials 100-199 only. The final set for v3 is trials 300-399, run once, never inspected before. Trials 200-299 stay reported as the v2 final result and are not reused. Same success rule as v2: paired 95 percent interval for share of time with error > 0.5 m excludes zero in v3's favour, and distance completed is not more than 10 percent below v2. The idler-fault condition is reported alongside as a limitation.

v3 landmark design (written before building): landmarks at 6, 12 and 18 m along the tunnel. When the true position crosses a landmark, the robot gets one fix: measured along-track position = landmark position + noise (std 0.05 m). Detection is 100 percent in the first test; missed detections are a later sensitivity test. Innovation check: normalised innovation squared (NIS) above 6.63 (chi-square, 1 degree of freedom, 99 percent) counts as a disagreement and lowers confidence. These numbers are fixed now. Tuning is allowed only on development trials 100-199. Limits: the landmark position is assumed known exactly, detection has no delay, and in slip trials the robot often travels only 13 to 15 m, so it may never reach the 18 m landmark. Simulation only.

v3 rule (written before building): a landmark fix is always applied to the filter (accept). The normalised innovation squared (NIS) is also recorded. NIS above 6.63 counts as a disagreement, and the confidence logic will use it in a later step. Fix noise variance = 0.05 squared. Tested on development trials 100-199 only.

v3 per-trial measures (written before running, dev trials 100-199 only): a trial is flagged if any landmark fix has NIS above 6.63. Reported per condition: share of trials flagged; among trials with final error above 0.5 m, the share NOT flagged (missed); among trials with final error below 0.5 m, the share flagged (false alarms). For the idler-fault condition, detection counts only fixes after the fault time. The NIS limit 6.63 is not changed. Observed before this step: 11 percent of baseline fixes exceeded 6.63 (honest filter would give about 1 percent), so the filter is somewhat overconfident.

![v2 steady slip, trial 101](results/neuronav_v2_trial101.gif)

![Webots run, injected slip](results/webots_live.png)
