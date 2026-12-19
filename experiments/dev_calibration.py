import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
import v2_lib as lib
import run_trials as rt

FIRST = int(sys.argv[1]) if len(sys.argv) > 1 else 100
N = int(sys.argv[2]) if len(sys.argv) > 2 else 100
START = 250
STEP = 25

rows = []
confs = {"v1": [], "v2": []}
oks = {"v1": [], "v2": []}

for t in range(FIRST, FIRST + N):
    onset, level = lib.make_scenario_v2(t)
    seed = 200000 + t
    sf = lib.slip_fn_v2(onset, level)

    c1 = rt.Brain(use_logic=True)
    d1 = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf, controller=c1.controller)
    for i in range(c1.last + 1, rt.N_STEPS):
        c1.process(d1, i)
    m1 = rt.metrics(d1, c1.est_x, c1.est_y)
    e1 = np.hypot(c1.est_x - d1["x"], c1.est_y - d1["y"])
    confs["v1"].append(c1.conf[START::STEP])
    oks["v1"].append(e1[START::STEP] < config.ERROR_LIMIT)

    b2 = lib.Brain2()
    d2 = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf, controller=b2.controller)
    for i in range(b2.last + 1, rt.N_STEPS):
        b2.process(d2, i)
    m2 = rt.metrics(d2, b2.est_x, b2.est_y)
    e2 = np.hypot(b2.est_x - d2["x"], b2.est_y - d2["y"])
    confs["v2"].append(b2.conf[START::STEP])
    oks["v2"].append(e2[START::STEP] < config.ERROR_LIMIT)

    rows.append((onset == 0.0, m1, m2))
    if (t - FIRST + 1) % 10 == 0:
        print("done", t - FIRST + 1, "of", N, flush=True)


def ci(v):
    v = np.array(v, dtype=float)
    return v.mean(), 1.96 * v.std(ddof=1) / np.sqrt(len(v))


print()
print("version  final>0.5m   time err>0.5 m (95% CI)   distance (m)")
for k, name in ((1, "v1"), (2, "v2")):
    fw = np.mean([r[k]["final_err"] > 0.5 for r in rows])
    w, wh = ci([r[k]["frac_wrong"] for r in rows])
    d, dh = ci([r[k]["dist"] for r in rows])
    print(f"{name:7s}  {fw:6.2f}       {w:.3f} +/- {wh:.3f}          {d:5.1f} +/- {dh:.1f}")

diff = [r[2]["frac_wrong"] - r[1]["frac_wrong"] for r in rows]
m, h = ci(diff)
print("v2 minus v1, time err>0.5 m:", round(m, 3), "+/-", round(h, 3), "(negative = v2 better)")

edges = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0000001]
for name in ("v1", "v2"):
    conf = np.concatenate(confs[name])
    ok = np.concatenate(oks[name])
    idx = np.digitize(conf, edges) - 1
    print()
    print(name, ": bin | samples | mean confidence | fraction right")
    for b in range(5):
        m_ = idx == b
        if m_.sum() == 0:
            print(f"  {edges[b]:.1f}-{min(edges[b+1],1.0):.1f} | 0 | - | -")
        else:
            print(f"  {edges[b]:.1f}-{min(edges[b+1],1.0):.1f} | {m_.sum():6d} | {conf[m_].mean():.3f} | {ok[m_].mean():.3f}")