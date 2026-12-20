import os
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

R = 0.0205
base = r"C:\Users\AASHIKA P\OneDrive\Documents\my_project\controllers\neuronav_logger"
runs = {"no slip": "log.csv", "slip from 20 s": "log_slip.csv"}

fig, ax = plt.subplots(2, 1, figsize=(8, 7))
for label, fn in runs.items():
    d = pd.read_csv(os.path.join(base, fn))
    enc = R * (d["enc_left"] + d["enc_right"]) / 2
    enc = enc - enc.iloc[0]
    true = d["true_x"] - d["true_x"].iloc[0]
    print(label, "| rows", len(d), "| duration", round(d["t"].iloc[-1], 1),
          "| true", round(true.iloc[-1], 3), "| encoder", round(enc.iloc[-1], 3),
          "| encoder minus true", round(enc.iloc[-1] - true.iloc[-1], 3))
    ax[0].plot(d["t"], true, label="true: " + label)
    ax[0].plot(d["t"], enc, "--", label="encoder: " + label)
    ax[1].plot(d["t"], enc - true, label=label)

ax[0].set_ylabel("distance (m)")
ax[0].legend(fontsize=8)
ax[0].set_title("Webots: no slip vs injected slip (simulation)")
ax[1].set_ylabel("encoder minus true (m)")
ax[1].set_xlabel("time (s)")
ax[1].legend()
os.makedirs("results", exist_ok=True)
fig.savefig("results/webots_slip.png", dpi=150, bbox_inches="tight")
print("saved results/webots_slip.png")