import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import config
import run_trials as rt
import v2_lib as lib

TRIAL = int(sys.argv[1]) if len(sys.argv) > 1 else 101
STEP = 15      # one frame per 0.3 s of simulated time

onset, level = lib.make_scenario_v2(TRIAL)
sf = lib.slip_fn_v2(onset, level)
d = rt.drive(*rt.ARGS, seed=200000 + TRIAL, noise=True, slip=sf)

plain = rt.Brain(use_logic=False)
v2 = lib.Brain2(use_behaviour=False)
for i in range(rt.N_STEPS):
    plain.process(d, i)
    v2.process(d, i)

t = d["t"]
enc_dist = np.cumsum((d["enc_l"] + d["enc_r"]) / 2)
err_p = np.hypot(plain.est_x - d["x"], plain.est_y - d["y"])
err_v = np.hypot(v2.est_x - d["x"], v2.est_y - d["y"])

kind = "steady slip from t=0" if onset == 0.0 else "slip starts at %.0f s" % onset

fig = plt.figure(figsize=(12, 6.5))
gs = fig.add_gridspec(2, 3, height_ratios=[0.8, 1.2], hspace=0.55, wspace=0.3)
axT = fig.add_subplot(gs[0, :])
axE = fig.add_subplot(gs[1, 0])
axD = fig.add_subplot(gs[1, 1])
axK = fig.add_subplot(gs[1, 2])
fig.suptitle("NeuroNav v2 | trial %d | %s, slip level %.2f | SIMULATION (modelled idler)"
             % (TRIAL, kind, level), fontsize=10)

# tunnel
axT.set_xlim(-0.5, 19)
axT.set_ylim(-1.5, 1.5)
axT.axhline(1.0, color="k", lw=3)
axT.axhline(-1.0, color="k", lw=3)
axT.set_yticks([])
axT.set_xlabel("distance along tunnel (m)", fontsize=8)
trail_t, = axT.plot([], [], "k-", lw=1, alpha=0.4)
robot, = axT.plot([], [], "ks", ms=11, label="true robot")
est_p, = axT.plot([], [], "o", ms=15, mfc="none", mew=3, color="tab:red", label="plain EKF belief")
est_v, = axT.plot([], [], "o", ms=15, mfc="none", mew=3, color="tab:green", label="v2 belief")
axT.legend(loc="upper left", fontsize=8, ncol=3)
txt = axT.text(0.99, 0.06, "", transform=axT.transAxes, ha="right", fontsize=9)

# error
axE.plot(t, err_p, color="tab:red", label="plain EKF")
axE.plot(t, err_v, color="tab:green", label="v2")
axE.axhline(config.ERROR_LIMIT, color="gray", ls="--", lw=1)
axE.set_title("position error (m)", fontsize=9)
axE.set_xlabel("time (s)", fontsize=8)
axE.legend(fontsize=8, loc="upper left")
cur_e = axE.axvline(0, color="k", lw=1)

# distance
axD.plot(t, d["x"], color="k", label="true")
axD.plot(t, enc_dist, color="tab:red", ls="--", label="encoders claim")
axD.plot(t, v2.est_x, color="tab:green", label="v2 estimate")
axD.set_title("distance travelled (m)", fontsize=9)
axD.set_xlabel("time (s)", fontsize=8)
axD.legend(fontsize=8, loc="upper left")
cur_d = axD.axvline(0, color="k", lw=1)

# slip scale
axK.plot(t, d["slip"], color="k", ls="--", label="true slip")
axK.plot(t, v2.k, color="tab:green", label="v2 estimate k")
axK.set_ylim(0.6, 1.1)
axK.set_title("slip scale k (1.0 = no slip)", fontsize=9)
axK.set_xlabel("time (s)", fontsize=8)
axK.legend(fontsize=8, loc="lower left")
cur_k = axK.axvline(0, color="k", lw=1)


def update(i):
    robot.set_data([d["x"][i]], [d["y"][i]])
    est_p.set_data([plain.est_x[i]], [plain.est_y[i]])
    est_v.set_data([v2.est_x[i]], [v2.est_y[i]])
    trail_t.set_data(d["x"][:i + 1], d["y"][:i + 1])
    for c in (cur_e, cur_d, cur_k):
        c.set_xdata([t[i], t[i]])
    slip_txt = "SLIP ACTIVE" if d["slip"][i] < 0.99 else ""
    txt.set_text("t=%.1f s  plain error=%.2f m  v2 error=%.2f m  %s"
                 % (t[i], err_p[i], err_v[i], slip_txt))


anim = FuncAnimation(fig, update, frames=range(0, rt.N_STEPS, STEP), blit=False)
os.makedirs("results", exist_ok=True)
out = "results/neuronav_v2_trial%d.gif" % TRIAL
anim.save(out, writer=PillowWriter(fps=20), dpi=70)
print("saved", out)