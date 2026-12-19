import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive

args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)
dt = config.DT

# A. Steady slip 0.8 from the start: does the accelerometer see anything?
dA = drive(*args, seed=config.SEED, noise=True, slip=0.8)
dN = drive(*args, seed=config.SEED, noise=True, slip=1.0)
print("A steady slip:  mean acc slip 0.8 =", dA["acc"][5:].mean(), " mean acc no slip =", dN["acc"][5:].mean())

# B. Slip starts at t = 30 s (drops from 1.0 to 0.8)
slip_fn = lambda t: 1.0 if t < 30.0 else 0.8
dB = drive(*args, seed=config.SEED, noise=True, slip=slip_fn)
k = int(30.0 / dt)
print("B slip onset:   acc in the 5 steps at onset =", dB["acc"][k:k + 5])
print("                typical acc noise std       =", dB["acc"][:k - 10].std())
print("                true speed before/after     =", 0.3, 0.3 * 0.8)

# C. Zero noise check: acceleration spike should be exactly (0.24 - 0.30)/dt at onset
dC = drive(*args, seed=config.SEED, noise=False, slip=slip_fn)
print("C no noise:     acc at onset step =", dC["acc"][k], " expected", (0.24 - 0.30) / dt)