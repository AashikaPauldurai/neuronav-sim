import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from neuronav.faults import SlipOnsetDetector

args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)
dt = config.DT
t0 = 30.0
k = int(t0 / dt)


def run(slip_fn, seed):
    d = drive(*args, seed=seed, noise=True, slip=slip_fn)
    det = SlipOnsetDetector(calib_steps=250, window_steps=25, threshold_sigma=5.0)
    flags = np.array([det.update(a) for a in d["acc"]])
    return flags


# Ramped onset over 0.3 s at t = 30 s
def ramp_slip(t):
    if t < t0:
        return 1.0
    if t >= t0 + 0.3:
        return 0.8
    return 1.0 - 0.2 * (t - t0) / 0.3


def no_slip(t):
    return 1.0


n_runs = 20
hits, delays, false_runs = 0, [], 0
for s in range(n_runs):
    f = run(ramp_slip, 1000 + s)
    after = np.where(f[k - 5:])[0]
    if len(after) > 0:
        hits += 1
        delays.append((after[0] - 5) * dt)
    if f[:k - 5].any():
        false_runs += 1
print("WITH SLIP onset: detected in", hits, "of", n_runs, "runs; mean delay (s) =",
      np.mean(delays) if delays else None)
print("   false alarms before onset in", false_runs, "of", n_runs, "runs")

fa = 0
for s in range(n_runs):
    f = run(no_slip, 2000 + s)
    if f[250:].any():
        fa += 1
print("NO SLIP: false alarm in", fa, "of", n_runs, "runs (60 s each)")