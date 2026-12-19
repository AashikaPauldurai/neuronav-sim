import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import config
import run_trials as rt

TRIAL = int(sys.argv[1]) if len(sys.argv) > 1 else 0
STEP = 15          # one frame every 0.3 s of simulated time

onset, level = rt.make_scenario(TRIAL)
seed = 200000 + TRIAL
sf = rt.slip_fn_for(onset, level)

# Plain EKF, full speed
d_e = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf)
be = rt.Brain(use_logic=False)
for i in range(rt.N_STEPS):
    be.process(d_e, i)

# Full NeuroNav, driven live
bn = rt.Brain(use_logic=True)
d_n = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf, controller=bn.controller)
for i in range(bn.last + 1, rt.N_STEPS):
    bn.process(d_n, i)

t = d_e["t"]
err_e = np.hypot(be.est_x - d_e["x"], be.est_y - d_e["y"])
err_n = np.hypot(bn.est_x - d_n["x"], bn.est_y - d_n["y"])


def color(c):
    if c >= 0.8:
        return "green"
    if c >= 0.4:
        return "orange"
    return "red"


fig = plt.figure(figsize=(10, 7))
gs = fig.add_gridspec(3, 1, height_ratios=[1, 1, 1.3], hspace=0.7)
axE = fig.add_subplot(gs[0])
axN = fig.add_subplot(gs[1])
axT = fig.add_subplot(gs[2])
fig.suptitle("NeuroNav simulation | trial %d | slip starts at %.0f s, level %.2f | SIMULATION ONLY"
             % (TRIAL, onset, level), fontsize=10)


def setup_tunnel(ax, title):
    ax.set_xlim(-0.5, 18.5)
    ax.set_ylim(-1.4, 1.4)
    ax.axhline(1.0, color="k", lw=3)
    ax.axhline(-1.0, color="k", lw=3)
    ax.set_yticks([])
    ax.set_xlabel("distance along tunnel (m)", fontsize=8)
    ax.set_title(title, fontsize=10, loc="left")


setup_tunnel(axE, "Plain EKF (no confidence logic)")
setup_tunnel(axN, "NeuroNav (confidence, slow, stop)")

true_e, = axE.plot([], [], "ks", ms=9)
est_e, = axE.plot([], [], "o", ms=14, mfc="none", mew=3)
true_n, = axN.plot([], [], "ks", ms=9)
est_n, = axN.plot([], [], "o", ms=14, mfc="none", mew=3)
txt_e = axE.text(0.99, 0.05, "", transform=axE.transAxes, ha="right", fontsize=9)
txt_n = axN.text(0.99, 0.05, "", transform=axN.transAxes, ha="right", fontsize=9)

axT.plot(t, err_e, color="tab:red", label="EKF true error")
axT.plot(t, err_n, color="tab:blue", label="NeuroNav true error")
axT.axhline(config.ERROR_LIMIT, color="gray", ls="--", lw=1)
axT.set_xlabel("time (s)", fontsize=8)
axT.set_ylabel("true error (m)", fontsize=8)
axT.legend(loc="upper left", fontsize=8)
cursor = axT.axvline(0.0, color="k", lw=1)

axC = axT.twinx()
axC.plot(t, bn.conf, color="tab:blue", ls=":", lw=1)
axC.set_ylabel("NeuroNav confidence (dotted)", fontsize=8)
axC.set_ylim(0, 1.05)


def update(i):
    true_e.set_data([d_e["x"][i]], [d_e["y"][i]])
    est_e.set_data([be.est_x[i]], [be.est_y[i]])
    est_e.set_markeredgecolor(color(be.conf[i]))
    slip_txt = "SLIP ACTIVE" if d_e["slip"][i] < 0.99 else ""
    txt_e.set_text("t=%.1f s  error=%.2f m  confidence=%.2f  %s"
                   % (t[i], err_e[i], be.conf[i], slip_txt))

    true_n.set_data([d_n["x"][i]], [d_n["y"][i]])
    est_n.set_data([bn.est_x[i]], [bn.est_y[i]])
    est_n.set_markeredgecolor(color(bn.conf[i]))
    sc = d_n["scale"][i]
    if sc >= 0.99:
        state = "NORMAL"
    elif sc > 0.01:
        state = "SLOW"
    else:
        state = "STOPPED"
    txt_n.set_text("t=%.1f s  error=%.2f m  confidence=%.2f  %s  %s"
                   % (t[i], err_n[i], bn.conf[i], state, slip_txt))
    cursor.set_xdata([t[i], t[i]])


frames = range(0, rt.N_STEPS, STEP)
anim = FuncAnimation(fig, update, frames=frames, blit=False)
os.makedirs("results", exist_ok=True)
out = "results/neuronav_demo_trial%d.gif" % TRIAL
anim.save(out, writer=PillowWriter(fps=20), dpi=70)
print("saved", out)