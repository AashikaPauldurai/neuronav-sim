import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = r"C:\Users\AASHIKA P\OneDrive\Documents\my_project\controllers\neuronav_logger\log_live.csv"
d = np.genfromtxt(path, delimiter=",", names=True)

t = d["t"]
true_d = d["true_x"] - d["true_x"][0]
dr_d = d["dr_x"] - d["true_x"][0]
v2_d = d["v2_x"] - d["true_x"][0]

fig, ax = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
ax[0].plot(t, true_d, "k", label="true")
ax[0].plot(t, dr_d, "r", label="encoders only")
ax[0].plot(t, v2_d, "g", label="v2 (idler)")
ax[0].set_ylabel("distance (m)")
ax[0].legend()

ax[1].plot(t, dr_d - true_d, "r", label="encoders only")
ax[1].plot(t, v2_d - true_d, "g", label="v2")
ax[1].axhline(0.5, color="gray", ls="--", lw=1)
ax[1].axhline(-0.5, color="gray", ls="--", lw=1)
ax[1].set_ylabel("error (m)")
ax[1].legend()

ax[2].plot(t, d["k"], "b", label="estimated k")
ax[2].plot(t, d["conf"], "m", label="confidence")
ax[2].set_ylabel("k and confidence")
ax[2].set_xlabel("time (s)")
ax[2].legend()

fig.suptitle("Webots run with injected slip from 20 s (SIMULATION)", fontsize=10)
out = "results/webots_live.png"
os.makedirs("results", exist_ok=True)
fig.savefig(out, dpi=150, bbox_inches="tight")

i = len(t) - 1
print("duration", round(t[i], 1), "| true", round(true_d[i], 3),
      "| encoder error", round(dr_d[i] - true_d[i], 3),
      "| v2 error", round(v2_d[i] - true_d[i], 3),
      "| k end", round(d["k"][i], 3))
print("saved", out)