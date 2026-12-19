import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF

HW = 1.0


def run(d, use_tof, ekf_start_y=0.0):
    ekf = EKF(config.DT, config.EKF_Q_HEADING, config.EKF_Q_POS,
              config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    ekf.x[1] = ekf_start_y
    n = len(d["t"])
    err = np.zeros(n)
    pyy = np.zeros(n)
    for i in range(n):
        ekf.predict(d["gyro"][i], (d["enc_l"][i] + d["enc_r"][i]) / 2)
        if use_tof:
            ekf.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
            ekf.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
        err[i] = np.hypot(ekf.x[0] - d["x"][i], ekf.x[1] - d["y"][i])
        pyy[i] = ekf.P[1, 1]
    return ekf, err, pyy


args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)

# 1. Zero noise
d0 = drive(*args, seed=config.SEED, noise=False)
_, e0, _ = run(d0, True)
print("ZERO NOISE with ToF: max error (m) =", e0.max())

# 2. Noisy: dead reckoning vs EKF with ToF, same data
d1 = drive(*args, seed=config.SEED, noise=True)
_, e_dr, p_dr = run(d1, False)
ekf, e_ekf, p_ekf = run(d1, True)
print("NOISY 60 s: dead reckoning final error =", e_dr[-1])
print("            EKF + ToF final error      =", e_ekf[-1])
print("            EKF + ToF max error        =", e_ekf.max())
print("            P[y,y] dead reck. / EKF    =", p_dr[-1], p_ekf[-1])
print("            estimated bias vs true     =", ekf.x[4], "(true bias from test_gyro: about 0.0009)")

# 3. ToF OFF for the second half: covariance must grow again
d2 = dict(d1)
d2["tof_left"] = d1["tof_left"].copy()
d2["tof_right"] = d1["tof_right"].copy()
d2["tof_left"][1500:] = np.nan
d2["tof_right"][1500:] = np.nan
_, e2, p2 = run(d2, True)
print("ToF OFF after 30 s: P[y,y] at 30 s / 60 s =", p2[1499], p2[-1])