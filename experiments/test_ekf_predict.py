import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF


def run_predict(d, with_noise_model=True):
    ekf = EKF(config.DT, config.EKF_Q_HEADING, config.EKF_Q_POS,
              config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    xs = np.zeros(len(d["t"]))
    ys = np.zeros(len(d["t"]))
    for i in range(len(d["t"])):
        ekf.predict(d["gyro"][i], (d["enc_l"][i] + d["enc_r"][i]) / 2)
        xs[i], ys[i] = ekf.x[0], ekf.x[1]
    return ekf, xs, ys


args = (StraightTunnel(1.0), config.SPEED, 0.0, 20.0, config.DT, config.WHEEL_BASE)

# 1. Zero noise: error should be tiny
d0 = drive(*args, seed=config.SEED, noise=False)
ekf0, xs, ys = run_predict(d0)
err0 = np.hypot(xs - d0["x"], ys - d0["y"])
print("ZERO NOISE: final error (m)   =", err0[-1])
print("            max error (m)     =", err0.max())

# 2. With noise: error grows, covariance grows too
d1 = drive(*args, seed=config.SEED, noise=True)
ekf1, xs1, ys1 = run_predict(d1)
err1 = np.hypot(xs1 - d1["x"], ys1 - d1["y"])
print("WITH NOISE: final error (m)   =", err1[-1])
print("            P[x,x] start/end  =", 1e-6, ekf1.P[0, 0])
print("            P[heading] end    =", ekf1.P[2, 2])