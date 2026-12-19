import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import v2_lib as lib

first = int(sys.argv[1]) if len(sys.argv) > 1 else 100
n = int(sys.argv[2]) if len(sys.argv) > 2 else 10

rows = []
for t in range(first, first + n):
    onset, level, plain, v1, v2 = lib.run_trial_v2(t)
    rows.append((plain, v1, v2))
    kind = "steady    " if onset == 0.0 else "onset %2.0f s" % onset
    print("trial", t, kind, "slip", round(level, 2),
          "| final err plain/v1/v2 =", round(plain["final_err"], 2),
          round(v1["final_err"], 2), round(v2["final_err"], 2),
          "| dist v1/v2 =", round(v1["dist"], 1), round(v2["dist"], 1))

names = ["plain EKF", "v1 NeuroNav", "v2"]
print()
print("version       mean final err (m)   mean time err>0.5 m   mean distance (m)")
for k, name in enumerate(names):
    fe = np.mean([r[k]["final_err"] for r in rows])
    fw = np.mean([r[k]["frac_wrong"] for r in rows])
    di = np.mean([r[k]["dist"] for r in rows])
    print(f"{name:12s}  {fe:10.3f}           {fw:10.3f}            {di:10.1f}")
print("trials with final error > 0.5 m (plain, v1, v2):",
      [sum(r[k]["final_err"] > 0.5 for r in rows) for k in range(3)], "of", n)