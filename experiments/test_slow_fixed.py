import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from neuronav.faults import SlipOnsetDetector

dt = config.DT
V = config.SPEED
args = (StraightTunnel(1.0), V, 0.0, 60.0, dt, config.WHEEL_BASE)
k = int(20.0 / dt)
t_slip = 30.0


def make_ctrl(ramp_steps):
    def ctrl(i, out):
        if i < k:
            return 1.0
        if i >= k + ramp_steps:
            return 0.5
        return 1.0 - 0.5 * (i - k) / ramp_steps
    return ctrl


def ramp_slip(t):
    if t < t_slip:
        return 1.0
    if t >= t_slip + 0.3:
        return 0.8
    return 1.0 - 0.2 * (t - t_slip) / 0.3


def flags_for(d, fixed):
    det = SlipOnsetDetector(calib_steps=250, window_steps=25, threshold_sigma=5.0)
    out = []
    prev = V
    for i in range(len(d["t"])):
        cmd = V * d["scale"][i]
        expected = (cmd - prev) / dt
        prev = cmd
        a = d["acc"][i] - (expected if fixed else 0.0)
        out.append(det.update(a))
    return np.array(out)


for ramp_steps, label in ((1, "instant"), (15, "0.3 s ramp"), (50, "1.0 s ramp")):
    fa_old = fa_new = 0
    for s in range(20):
        d = drive(*args, seed=4000 + s, noise=True, slip=1.0, controller=make_ctrl(ramp_steps))
        fa_old += int(flags_for(d, False)[k - 5:].any())
        fa_new += int(flags_for(d, True).any())
    print("slow-down,", label, ": false flags old =", fa_old, "of 20; fixed =", fa_new, "of 20")

# Real slip must still be caught while the robot is cruising at half speed
hits = 0
for s in range(20):
    d = drive(*args, seed=5000 + s, noise=True, slip=ramp_slip, controller=make_ctrl(15))
    f = flags_for(d, True)
    hits += int(f[int(t_slip / dt) - 5:].any())
print("real slip at half speed (fixed detector): detected in", hits, "of 20")