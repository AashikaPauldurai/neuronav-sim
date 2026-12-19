import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import run_trials as rt

N = int(sys.argv[1]) if len(sys.argv) > 1 else 100
names = ["IMU-only", "EKF", "NeuroNav"]

rows = []
for t in range(N):
    onset, level, a, b, c = rt.run_trial(t)
    rows.append((onset, level, a, b, c))
    if (t + 1) % 10 == 0:
        print("done", t + 1, "of", N, flush=True)

os.makedirs("results", exist_ok=True)
with open("results/trials.csv", "w") as f:
    f.write("trial,onset,level,version,final_err,err_per_m,dist,frac_wrong\n")
    for t, (onset, level, a, b, c) in enumerate(rows):
        for name, m in zip(names, (a, b, c)):
            f.write(f"{t},{onset:.3f},{level:.3f},{name},{m['final_err']:.4f},"
                    f"{m['err_per_m']:.5f},{m['dist']:.3f},{m['frac_wrong']:.4f}\n")


def stat(vals):
    v = np.array(vals)
    half = 1.96 * v.std(ddof=1) / np.sqrt(len(v))
    return v.mean(), half


print()
print("version    err per metre (95% CI)   distance done (of 18 m)   time with error > 0.5 m")
for k, name in enumerate(names):
    e, eh = stat([r[2 + k]["err_per_m"] for r in rows])
    d, dh = stat([r[2 + k]["dist"] for r in rows])
    w, wh = stat([r[2 + k]["frac_wrong"] for r in rows])
    print(f"{name:9s}  {e:.4f} +/- {eh:.4f}        {d:5.1f} +/- {dh:.1f}            {w:.3f} +/- {wh:.3f}")

diff = [r[4]["err_per_m"] - r[3]["err_per_m"] for r in rows]
m, h = stat(diff)
print()
print("NeuroNav minus EKF, error per metre:", round(m, 4), "+/-", round(h, 4),
      "(negative = NeuroNav lower)")
print("Trials where NeuroNav final error > 0.5 m:",
      sum(r[4]["final_err"] > 0.5 for r in rows), "of", N)