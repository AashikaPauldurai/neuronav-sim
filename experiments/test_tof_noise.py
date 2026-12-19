import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
from sim.sensors import ToF

n = 20000
s = ToF(make_rng(config.SEED), config.TOF_NOISE_STD, config.TOF_DROPOUT_PROB, config.TOF_MAX_RANGE)
r = np.array([s.read(1.0) for _ in range(n)])
good = r[~np.isnan(r)]
print("mean of good readings =", good.mean(), " (true = 1.0)")
print("std of good readings  =", good.std(), " (set =", config.TOF_NOISE_STD, ")")
print("dropout fraction      =", np.isnan(r).mean(), " (set =", config.TOF_DROPOUT_PROB, ")")

far = ToF(make_rng(config.SEED), config.TOF_NOISE_STD, 0.0, config.TOF_MAX_RANGE)
print("reading at 5 m (beyond range) =", far.read(5.0))