import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from neuronav.faults import SlipOnsetDetector

dt = config.DT
args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, dt, config.WHEEL_BASE)
k = int(20.0 / dt)


def run(ramp_steps, seed):
    def ctrl(i, out):
        if i < k:
            return 1.0
        if i >= k + ramp_steps:
            return 0.5
        return 1.0 - 0.5 * (i - k) / ramp_steps

    d = drive(*args, seed=seed, noise=True, slip=1.0, controller=ctrl)
    det = SlipOnsetDetector(calib_steps=250, window_steps=25, threshold_sigma=5.0)
    flags = np.array([det.update(a) for a in d["acc"]])
    return flags[k - 5:].any(), flags[:k - 5].any()


for ramp_steps, label in ((1, "instant"), (15, "0.3 s ramp"), (50, "1.0 s ramp")):
    hits = 0
    early = 0
    for s in range(20):
        h, e = run(ramp_steps, 4000 + s)
        hits += int(h)
        early += int(e)
    print("slow-down,", label, ": false slip flag in", hits, "of 20 runs; flags before slow-down:", early)