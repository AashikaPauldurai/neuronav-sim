import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive

args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)

d0 = drive(*args, seed=config.SEED, noise=False, slip=0.8)
print("NO NOISE, slip 0.8: idler total =", d0["idler"].sum(), " true x =", d0["x"][-1])
print("                    drive encoders =", (d0["enc_l"].sum() + d0["enc_r"].sum()) / 2)

d1 = drive(*args, seed=config.SEED, noise=True, slip=0.8)
print("NOISY: idler / true distance =", d1["idler"].sum() / d1["x"][-1], " (expect about 1 +/- 0.03)")