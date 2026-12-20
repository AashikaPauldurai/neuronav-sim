import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WHEEL_R = 0.0205
d = pd.read_csv("webots_project/controllers/neuronav_logger/log.csv")

enc = WHEEL_R * (d["enc_left"] + d["enc_right"]) / 2
enc = enc - enc.iloc[0]
true = d["true_x"] - d["true_x"].iloc[0]

print("rows:", len(d), " duration (s):", round(d["t"].iloc[-1], 1))
print("true distance (m):", round(true.iloc[-1], 3))
print("encoder distance (m):", round(enc.iloc[-1], 3))
print("encoder / true:", round(enc.iloc[-1] / true.iloc[-1], 4))

fig, ax = plt.subplots(2, 1, figsize=(8, 6))
ax[0].plot(d["t"], true, label="true (Webots supervisor)")
ax[0].plot(d["t"], enc, "--", label="from wheel encoders")
ax[0].set_ylabel("distance (m)")
ax[0].legend()
ax[0].set_title("Webots baseline run, no slip (simulation)")
ax[1].plot(d["t"], enc - true, color="tab:red")
ax[1].set_ylabel("encoder minus true (m)")
ax[1].set_xlabel("time (s)")
os.makedirs("results", exist_ok=True)
fig.savefig("results/webots_baseline.png", dpi=150, bbox_inches="tight")
print("saved results/webots_baseline.png")