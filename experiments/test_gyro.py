import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
from sim.sensors import Gyro

# Robot is NOT turning, so any reading is pure error.
n = int(60.0 / config.DT)          # 60 seconds

g = Gyro(make_rng(config.SEED), config.GYRO_NOISE_STD, config.GYRO_BIAS_INIT_STD,
         config.GYRO_BIAS_WALK_STD, config.DT)
start_bias = g.bias
readings = np.array([g.read(0.0) for _ in range(n)])
print("start bias (rad/s) =", start_bias)
print("end bias (rad/s)   =", g.bias)
print("mean reading       =", readings.mean())
print("std of reading     =", readings.std())

# Integrate the gyro alone to see the heading error it would cause
heading_err = np.sum(readings) * config.DT
print("heading error after 60 s (rad) =", heading_err, " = ", np.degrees(heading_err), "deg")

# Same seed again must give identical numbers
g2 = Gyro(make_rng(config.SEED), config.GYRO_NOISE_STD, config.GYRO_BIAS_INIT_STD,
          config.GYRO_BIAS_WALK_STD, config.DT)
r2 = np.array([g2.read(0.0) for _ in range(n)])
print("repeatable with same seed:", np.array_equal(readings, r2))