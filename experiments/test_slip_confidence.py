import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from filters.ekf import EKF
from neuronav.faults import SlipOnsetDetector
from neuronav.confidence import confidence

HW = 1.0
dt = config.DT
args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, dt, config.WHEEL_BASE)
t0 = 30.0


def ramp_slip(t):
    if t < t0:
        return 1.0
    if t >= t0 + 0.3:
        return 0.8
    return 1.0 - 0.2 * (t - t0) / 0.3


def run(d, use_slip_logic):
    ekf = EKF(dt, config.EKF_Q_HEADING, config.EKF_Q_POS,
              config.EKF_Q_BIAS, config.EKF_P0_BIAS)
    det = SlipOnsetDetector(calib_steps=250, window_steps=25, threshold_sigma=5.0)
    n = len(d["t"])
    conf = np.zeros(n)
    err = np.zeros(n)
    suspected = False
    dist_since_flag = 0.0
    for i in range(n):
        enc = (d["enc_l"][i] + d["enc_r"][i]) / 2
        ekf.predict(d["gyro"][i], enc)
        ekf.update_tof_straight(d["tof_left"][i], +1, HW, config.EKF_TOF_R)
        ekf.update_tof_straight(d["tof_right"][i], -1, HW, config.EKF_TOF_R)
        flag = det.update(d["acc"][i])
        P_report = ekf.P
        if use_slip_logic:
            if flag and not suspected:
                suspected = True
                dist_since_flag = 0.0
            if suspected:
                dist_since_flag += enc
                P_report = ekf.along_track_cov(config.SLIP_UNCERTAINTY_FRAC * dist_since_flag)
        conf[i] = confidence(P_report, config.ERROR_LIMIT)
        err[i] = np.hypot(ekf.x[0] - d["x"][i], ekf.x[1] - d["y"][i])
    return conf, err


d = drive(*args, seed=3000, noise=True, slip=ramp_slip)
for label, flag in (("plain EKF      ", False), ("with slip logic", True)):
    c, e = run(d, flag)
    for sec in (29, 35, 45, 60):
        i = int(sec / dt) - 1
        print(label, "t =", sec, "s: confidence =", round(c[i], 4),
              " true error (m) =", round(e[i], 3))