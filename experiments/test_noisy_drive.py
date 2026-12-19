import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive

args = (StraightTunnel(1.0), config.SPEED, 0.0, 20.0, config.DT, config.WHEEL_BASE)

# 1. Noise OFF: sensors should be near perfect
d0 = drive(*args, seed=config.SEED, noise=False)
print("NO NOISE: gyro max abs      =", np.abs(d0["gyro"]).max())
print("          encoder total (m) =", (d0["enc_l"].sum() + d0["enc_r"].sum()) / 2, " (true 6.0)")
print("          ToF left range    =", d0["tof_left"].min(), d0["tof_left"].max())

# 2. Noise ON: same seed twice must match
d1 = drive(*args, seed=config.SEED, noise=True)
d2 = drive(*args, seed=config.SEED, noise=True)
print("NOISY:    repeatable        =", np.array_equal(d1["gyro"], d2["gyro"], equal_nan=True))
print("          ToF left std      =", np.nanstd(d1["tof_left"]))
print("          ToF dropouts      =", np.isnan(d1["tof_left"]).sum(), "of", len(d1["tof_left"]))

# 3. Slip 0.8: robot moves less, encoders still report full distance
d3 = drive(*args, seed=config.SEED, noise=False, slip=0.8)
print("SLIP 0.8: true final x      =", d3["x"][-1], " (expect 4.8)")
print("          encoder total (m) =", (d3["enc_l"].sum() + d3["enc_r"].sum()) / 2, " (expect about 6.0)")