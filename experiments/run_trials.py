import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from sim.rng import make_rng
from filters.ekf import EKF
from neuronav.faults import SlipOnsetDetector
from neuronav.confidence import confidence
from neuronav.behaviour import speed_scale

HW = 1.0
DT = config.DT
V = config.SPEED
DURATION = 60.0
N_STEPS = int(round(DURATION / DT))
ARGS = (StraightTunnel(HW), V, 0.0, DURATION, DT, config.WHEEL_BASE)

# IMU-only baseline: False = no bias correction (harshest).
# True = bias estimated from the first 5 s. Decide BEFORE the 100 trials.
IMU_BIAS_FROM_START = True


def make_scenario(trial):
    """Random scenario. Same trial number always gives the same scenario."""
    r = make_rng(100000 + trial)
    onset = r.uniform(15.0, 45.0)
    level = r.uniform(0.7, 0.9)
    return onset, level


def slip_fn_for(onset, level):
    def f(t):
        if t < onset:
            return 1.0
        if t >= onset + 0.3:
            return level
        return 1.0 - (1.0 - level) * (t - onset) / 0.3
    return f


class Brain:
    """EKF + slip logic + behaviour. Used live as the controller for version (c)."""

    def __init__(self, use_logic):
        self.use_logic = use_logic
        self.ekf = EKF(DT, config.EKF_Q_HEADING, config.EKF_Q_POS,
                       config.EKF_Q_BIAS, config.EKF_P0_BIAS)
        self.det = SlipOnsetDetector(calib_steps=250, window_steps=25,
                                     threshold_sigma=5.0)
        self.suspected = False
        self.dist_since_flag = 0.0
        self.prev_cmd = V
        self.conf = np.ones(N_STEPS)
        self.est_x = np.zeros(N_STEPS)
        self.est_y = np.zeros(N_STEPS)
        self.last = -1

    def process(self, out, i):
        """Feed the readings of step i (already stored in out)."""
        enc = (out["enc_l"][i] + out["enc_r"][i]) / 2
        self.ekf.predict(out["gyro"][i], enc)
        self.ekf.update_tof_straight(out["tof_left"][i], +1, HW, config.EKF_TOF_R)
        self.ekf.update_tof_straight(out["tof_right"][i], -1, HW, config.EKF_TOF_R)
        cmd = V * out["scale"][i]
        expected = (cmd - self.prev_cmd) / DT
        self.prev_cmd = cmd
        flag = self.det.update(out["acc"][i] - expected)
        P_rep = self.ekf.P
        if self.use_logic:
            if flag and not self.suspected:
                self.suspected = True
                self.dist_since_flag = 0.0
            if self.suspected:
                self.dist_since_flag += enc
                extra = config.SLIP_UNCERTAINTY_FRAC * self.dist_since_flag
                P_rep = self.ekf.along_track_cov(extra)
        self.conf[i] = confidence(P_rep, config.ERROR_LIMIT)
        self.est_x[i] = self.ekf.x[0]
        self.est_y[i] = self.ekf.x[1]
        self.last = i

    def controller(self, i, out):
        if i > 0 and self.last < i - 1:
            self.process(out, i - 1)
        if (not self.use_logic) or i == 0:
            return 1.0
        return speed_scale(self.conf[i - 1])


def run_imu_only(d):
    """Dead reckoning: gyro heading + encoder distance, no ToF."""
    x = 0.0
    y = 0.0
    th = 0.0
    if IMU_BIAS_FROM_START:
        bias_est = float(np.mean(d["gyro"][:250]))
    else:
        bias_est = 0.0
    n = len(d["t"])
    ex = np.zeros(n)
    ey = np.zeros(n)
    for i in range(n):
        enc = (d["enc_l"][i] + d["enc_r"][i]) / 2
        th += (d["gyro"][i] - bias_est) * DT
        x += enc * np.cos(th)
        y += enc * np.sin(th)
        ex[i] = x
        ey[i] = y
    return ex, ey


def metrics(d, ex, ey):
    err = np.hypot(ex - d["x"], ey - d["y"])
    dist = max(d["x"][-1], 1e-6)
    return {"final_err": err[-1],
            "err_per_m": err[-1] / dist,
            "dist": d["x"][-1],
            "frac_wrong": float(np.mean(err > config.ERROR_LIMIT))}


def run_trial(trial):
    onset, level = make_scenario(trial)
    seed = 200000 + trial
    sf = slip_fn_for(onset, level)

    # (a) IMU-only and (b) EKF, both at full speed, same drive
    d_full = drive(*ARGS, seed=seed, noise=True, slip=sf)
    ax, ay = run_imu_only(d_full)
    a = metrics(d_full, ax, ay)

    b_brain = Brain(use_logic=False)
    for i in range(N_STEPS):
        b_brain.process(d_full, i)
    b = metrics(d_full, b_brain.est_x, b_brain.est_y)

    # (c) full NeuroNav, driven live
    c_brain = Brain(use_logic=True)
    d_c = drive(*ARGS, seed=seed, noise=True, slip=sf,
                controller=c_brain.controller)
    for i in range(c_brain.last + 1, N_STEPS):
        c_brain.process(d_c, i)
    c = metrics(d_c, c_brain.est_x, c_brain.est_y)
    return onset, level, a, b, c


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    rows = []
    for t in range(n):
        onset, level, a, b, c = run_trial(t)
        rows.append((a, b, c))
        print("trial", t, "onset", round(onset, 1), "slip", round(level, 2),
              "| final err a/b/c =", round(a["final_err"], 2),
              round(b["final_err"], 2), round(c["final_err"], 2),
              "| dist c =", round(c["dist"], 1))
    for name, k in (("IMU-only", 0), ("EKF", 1), ("NeuroNav", 2)):
        e = np.array([r[k]["final_err"] for r in rows])
        print(name, "mean final error =", round(e.mean(), 3),
              " std =", round(e.std(), 3))
