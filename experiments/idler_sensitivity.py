import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
import run_trials as rt
import v2_lib as lib

FIRST = int(sys.argv[1]) if len(sys.argv) > 1 else 100
N = int(sys.argv[2]) if len(sys.argv) > 2 else 100
NAMES = ["baseline", "extra +3% scale", "extra +5% scale", "fault: reads 20% low"]


def modified(d, cond, trial):
    m = dict(d)
    idl = d["idler"].copy()
    if cond == 1:
        idl = idl * 1.03
    elif cond == 2:
        idl = idl * 1.05
    elif cond == 3:
        r = make_rng(300000 + trial)
        t_fault = r.uniform(15.0, 45.0)
        k = int(t_fault / config.DT)
        idl[k:] = idl[k:] * 0.8
    m["idler"] = idl
    return m


res = [{"final": [], "frac": [], "minconf": [], "endconf": []} for _ in NAMES]

for trial in range(FIRST, FIRST + N):
    onset, level = lib.make_scenario_v2(trial)
    sf = lib.slip_fn_v2(onset, level)
    d = rt.drive(*rt.ARGS, seed=200000 + trial, noise=True, slip=sf)
    for c in range(len(NAMES)):
        dm = modified(d, c, trial)
        b = lib.Brain2(use_behaviour=False)
        for i in range(rt.N_STEPS):
            b.process(dm, i)
        err = np.hypot(b.est_x - d["x"], b.est_y - d["y"])
        res[c]["final"].append(err[-1])
        res[c]["frac"].append(float(np.mean(err > config.ERROR_LIMIT)))
        res[c]["minconf"].append(float(b.conf.min()))
        res[c]["endconf"].append(float(b.conf[-1]))
    if (trial - FIRST + 1) % 10 == 0:
        print("done", trial - FIRST + 1, "of", N, flush=True)

print()
print("condition              mean final err | trials > 0.5 m | time err>0.5 m | mean min conf | mean end conf")
for c, name in enumerate(NAMES):
    r = res[c]
    print(f"{name:22s} {np.mean(r['final']):10.3f}     {sum(e > 0.5 for e in r['final']):6d} of {N}"
          f"     {np.mean(r['frac']):8.3f}       {np.mean(r['minconf']):8.3f}      {np.mean(r['endconf']):8.3f}")