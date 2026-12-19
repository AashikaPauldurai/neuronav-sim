import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import config
import run_trials as rt

N = int(sys.argv[1]) if len(sys.argv) > 1 else 100
START = 250     # skip the 5 s calibration period
STEP = 25       # sample every 0.5 s


def collect(trial):
    onset, level = rt.make_scenario(trial)
    seed = 200000 + trial
    sf = rt.slip_fn_for(onset, level)
    result = {}

    d = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf)
    b = rt.Brain(use_logic=False)
    for i in range(rt.N_STEPS):
        b.process(d, i)
    err = np.hypot(b.est_x - d["x"], b.est_y - d["y"])
    result["EKF"] = (b.conf[START::STEP], err[START::STEP])

    c = rt.Brain(use_logic=True)
    d2 = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf, controller=c.controller)
    for i in range(c.last + 1, rt.N_STEPS):
        c.process(d2, i)
    err2 = np.hypot(c.est_x - d2["x"], c.est_y - d2["y"])
    result["NeuroNav"] = (c.conf[START::STEP], err2[START::STEP])
    return result


data = {"EKF": ([], []), "NeuroNav": ([], [])}
for t in range(N):
    r = collect(t)
    for k in data:
        data[k][0].append(r[k][0])
        data[k][1].append(r[k][1])
    if (t + 1) % 10 == 0:
        print("done", t + 1, "of", N, flush=True)

edges = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0000001]
fig, ax = plt.subplots(figsize=(5, 5))
ax.plot([0, 1], [0, 1], "k--", label="perfect calibration")

for name in data:
    conf = np.concatenate(data[name][0])
    ok = np.concatenate(data[name][1]) < config.ERROR_LIMIT
    idx = np.digitize(conf, edges) - 1
    xs, ys = [], []
    print()
    print(name, ": confidence bin | samples | mean confidence | fraction with error < 0.5 m")
    for b in range(5):
        m = idx == b
        if m.sum() == 0:
            print(f"  {edges[b]:.1f}-{min(edges[b + 1], 1.0):.1f} | 0 | - | -")
            continue
        mc = conf[m].mean()
        fr = ok[m].mean()
        xs.append(mc)
        ys.append(fr)
        print(f"  {edges[b]:.1f}-{min(edges[b + 1], 1.0):.1f} | {m.sum():6d} | {mc:.3f} | {fr:.3f}")
    ax.plot(xs, ys, "o-", label=name)

ax.set_xlabel("confidence reported by the robot")
ax.set_ylabel("fraction of time error < 0.5 m")
ax.set_title("Calibration (simulation, %d trials)" % N)
ax.legend()
os.makedirs("results", exist_ok=True)
fig.savefig("results/calibration.png", dpi=150, bbox_inches="tight")
print()
print("saved results/calibration.png")