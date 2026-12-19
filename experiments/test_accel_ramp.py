import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive

args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)
dt = config.DT
t0 = 30.0
k = int(t0 / dt)

for ramp in (0.02, 0.1, 0.3, 0.5):
    def slip_fn(t, ramp=ramp):
        if t < t0:
            return 1.0
        if t >= t0 + ramp:
            return 0.8
        return 1.0 - 0.2 * (t - t0) / ramp

    d = drive(*args, seed=config.SEED, noise=True, slip=slip_fn)
    n_ramp = max(1, int(round(ramp / dt)))
    seg = d["acc"][k:k + n_ramp]
    bias_est = d["acc"][:k - 10].mean()
    noise_std = d["acc"][:k - 10].std()
    peak = np.abs(seg - bias_est).max()
    print("ramp", ramp, "s: peak acc change =", round(peak, 3),
          " noise std =", round(noise_std, 3),
          " peak / noise =", round(peak / noise_std, 1))