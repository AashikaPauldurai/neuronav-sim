import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF
from filters.ekf2 import EKF2

HW = 1.0
dt = config.DT
args = (StraightTunnel(HW), config.SPEED, 0.0, 60.0, dt, config.WHEEL_BASE)


def ramp(t):
    if t < 30.0:
        return 1.0
    if t >= 30.3:
        return 0.8
    return 1.0 - 0.2 * (t - 30.0) / 0.3


def run_v1(d):
    e = EKF(dt, config.EKF_Q_HEADING, config.EKF_Q_POS,
            config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    for i in range(len(d["t"])):
        enc = (d["enc_l"][i] + d["enc_r"][i]) / 2
        e.predict(d["gyro"][i], enc)
        e.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
        e.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
    return e


def run_v2(d):
    e = EKF2(dt, config.EKF_Q_HEADING, config.EKF_Q_POS, config.EKF_Q_BIAS,
             config.EKF_P0_BIAS, config.EKF2_Q_K, config.EKF2_P0_K, config.EKF2_R_IDLER)
    k_hist = np.zeros(len(d["t"]))
    for i in range(len(d["t"])):
        enc = (d["enc_l"][i] + d["enc_r"][i]) / 2
        e.predict(d["gyro"][i], enc)
        e.update_idler(d["idler"][i], enc)
        e.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
        e.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
        k_hist[i] = e.x[5]
    return e, k_hist


d = drive(*args, seed=config.SEED, noise=False, slip=0.8)
e2, k = run_v2(d)
print("NO NOISE, slip 0.8: v2 error =", abs(e2.x[0] - d["x"][-1]), " k end =", k[-1])

for label, slip, true_k in (("no slip   ", 1.0, 1.0),
                            ("slip 0.8  ", 0.8, 0.8),
                            ("onset 30 s", ramp, 0.8)):
    d = drive(*args, seed=config.SEED, noise=True, slip=slip)
    e1 = run_v1(d)
    e2, k = run_v2(d)
    print(label, "| v1 error =", round(abs(e1.x[0] - d["x"][-1]), 3),
          "| v2 error =", round(abs(e2.x[0] - d["x"][-1]), 3),
          "| v2 claimed std =", round(float(np.sqrt(e2.P[0, 0])), 3),
          "| k end =", round(k[-1], 3), " true", true_k)
    if slip is ramp:
        print("            k at 29 s, 30.5 s, 31 s =",
              round(k[int(29 / dt)], 3), round(k[int(30.5 / dt)], 3), round(k[int(31 / dt)], 3))