import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
from filters.ekf2 import EKF2
from neuronav.confidence import confidence
from neuronav.behaviour import speed_scale
import run_trials as rt

HW = rt.HW
DT = rt.DT
N_STEPS = rt.N_STEPS
ARGS = rt.ARGS


def make_scenario_v2(trial):
    """Even trial: slip onset at a random time (15-45 s).
    Odd trial: steady slip from t=0. Slip level 0.7-0.9 in both."""
    r = make_rng(100000 + trial)
    onset = r.uniform(15.0, 45.0)
    level = r.uniform(0.7, 0.9)
    if trial % 2 == 1:
        onset = 0.0
    return onset, level


def slip_fn_v2(onset, level):
    if onset == 0.0:
        return lambda t: level
    return rt.slip_fn_for(onset, level)


class Brain2:
    """v2: EKF2 (slip scale from the idler) + confidence from the covariance + behaviour."""

    def __init__(self, use_behaviour=True):
        self.use_behaviour = use_behaviour
        self.ekf = EKF2(DT, config.EKF_Q_HEADING, config.EKF_Q_POS, config.EKF_Q_BIAS,
                        config.EKF_P0_BIAS, config.EKF2_Q_K, config.EKF2_P0_K,
                        config.EKF2_R_IDLER)
        self.conf = np.ones(N_STEPS)
        self.est_x = np.zeros(N_STEPS)
        self.est_y = np.zeros(N_STEPS)
        self.k = np.ones(N_STEPS)
        self.last = -1

    def process(self, out, i):
        enc = (out["enc_l"][i] + out["enc_r"][i]) / 2
        self.ekf.predict(out["gyro"][i], enc)
        self.ekf.update_idler(out["idler"][i], enc)
        self.ekf.update_tof_straight(out["tof_left"][i], +1, HW, config.EKF_TOF_R)
        self.ekf.update_tof_straight(out["tof_right"][i], -1, HW, config.EKF_TOF_R)
        self.conf[i] = confidence(self.ekf.P, config.ERROR_LIMIT)
        self.est_x[i] = self.ekf.x[0]
        self.est_y[i] = self.ekf.x[1]
        self.k[i] = self.ekf.x[5]
        self.last = i

    def controller(self, i, out):
        if i > 0 and self.last < i - 1:
            self.process(out, i - 1)
        if (not self.use_behaviour) or i == 0:
            return 1.0
        return speed_scale(self.conf[i - 1])


def run_trial_v2(trial):
    onset, level = make_scenario_v2(trial)
    seed = 200000 + trial
    sf = slip_fn_v2(onset, level)

    # plain v1 EKF, full speed
    d_full = rt.drive(*ARGS, seed=seed, noise=True, slip=sf)
    b1 = rt.Brain(use_logic=False)
    for i in range(N_STEPS):
        b1.process(d_full, i)
    plain = rt.metrics(d_full, b1.est_x, b1.est_y)

    # full v1 NeuroNav, driven live
    c1 = rt.Brain(use_logic=True)
    d_c = rt.drive(*ARGS, seed=seed, noise=True, slip=sf, controller=c1.controller)
    for i in range(c1.last + 1, N_STEPS):
        c1.process(d_c, i)
    v1 = rt.metrics(d_c, c1.est_x, c1.est_y)

    # v2, driven live
    b2 = Brain2()
    d_2 = rt.drive(*ARGS, seed=seed, noise=True, slip=sf, controller=b2.controller)
    for i in range(b2.last + 1, N_STEPS):
        b2.process(d_2, i)
    v2 = rt.metrics(d_2, b2.est_x, b2.est_y)
    return onset, level, plain, v1, v2