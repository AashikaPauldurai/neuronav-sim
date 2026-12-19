import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF
from neuronav.confidence import confidence

HW = 1.0
args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)


def run(d, tof_off_after=None):
    ekf = EKF(config.DT, config.EKF_Q_HEADING, config.EKF_Q_POS,
              config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    n = len(d["t"])
    conf = np.zeros(n)
    err = np.zeros(n)
    for i in range(n):
        ekf.predict(d["gyro"][i], (d["enc_l"][i] + d["enc_r"][i]) / 2)
        if tof_off_after is None or i < tof_off_after:
            ekf.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
            ekf.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
        conf[i] = confidence(ekf.P, config.ERROR_LIMIT)
        err[i] = np.hypot(ekf.x[0] - d["x"][i], ekf.x[1] - d["y"][i])
    return conf, err


def show(label, conf, err):
    for sec in (10, 30, 60):
        i = int(sec / config.DT) - 1
        print(label, "t =", sec, "s: confidence =", round(conf[i], 4),
              " true error (m) =", round(err[i], 4))


d = drive(*args, seed=config.SEED, noise=True)
c, e = run(d)
show("ToF ON      ", c, e)

c2, e2 = run(d, tof_off_after=500)        # ToF lost after 10 s
show("ToF OFF @10s", c2, e2)

d3 = drive(*args, seed=config.SEED, noise=True, slip=0.8)
c3, e3 = run(d3)
show("SLIP 0.8    ", c3, e3)