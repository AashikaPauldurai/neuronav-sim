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
