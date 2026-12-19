import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.sensors import Encoder

enc = Encoder(config.WHEEL_RADIUS, config.TICKS_PER_REV)
n = int(20.0 / config.DT)                    # 20 s at 0.3 m/s = 6 m
step_dist = config.SPEED * config.DT

measured = sum(enc.read(step_dist) for _ in range(n))
true_dist = n * step_dist
print("true distance     =", true_dist)
print("encoder distance  =", measured)
print("difference (m)    =", true_dist - measured)
print("one tick (m)      =", enc.tick_dist)