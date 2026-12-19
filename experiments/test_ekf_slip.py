import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF

HW = 1.0


def run(d, use_tof):
    ekf = EKF(config.DT, config.EKF_Q_HEADING, config.EKF_Q_POS,
              config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    n = len(d["t"])
    err = np.zeros(n)
    sd = np.zeros(n)
    for i in range(n):
        ekf.predict(d["gyro"][i], (d["enc_l"][i] + d["enc_r"][i]) / 2)
        if use_tof:
            ekf.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
            ekf.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
        err[i] = abs(ekf.x[0] - d["x"][i])          # error along the tunnel
        sd[i] = np.sqrt(ekf.P[0, 0])                 # what the filter claims
    return err, sd


args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)

for slip in (1.0, 0.9, 0.8):
    d = drive(*args, seed=config.SEED, noise=True, slip=slip)
    err, sd = run(d, True)
    print("slip", slip, ": along-tunnel error at 60 s =", err[-1], " filter claims std =", sd[-1])