import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
from sim.landmarks import LandmarkSensor
import run_trials as rt
import v2_lib as lib
from brain3 import Brain3

FIRST = int(sys.argv[1]) if len(sys.argv) > 1 else 100
N = int(sys.argv[2]) if len(sys.argv) > 2 else 100
if FIRST < 100 or FIRST + N > 200:
    raise SystemExit("v3 is tuned on development trials 100-199 only")

NAMES = ["baseline", "extra +5% scale", "fault: reads 20% low"]
LM = (6.0, 12.0, 18.0)
LIMIT = config.LANDMARK_NIS_LIMIT


def fault_time(trial):
    r = make_rng(300000 + trial)
    return r.uniform(15.0, 45.0)


def modified(d, cond, trial):
    m = dict(d)
    idl = d["idler"].copy()
    if cond == 1:
        idl = idl * 1.05
    elif cond == 2:
        k = int(fault_time(trial) / config.DT)
        idl[k:] = idl[k:] * 0.8
    m["idler"] = idl
    return m


def new_res():
    return {"final": [], "frac": [], "nis": [], "nfix": [], "flagged": [],
            "post_has_fix": [], "post_flagged": []}


res = [new_res() for _ in NAMES]

for trial in range(FIRST, FIRST + N):
    onset, level = lib.make_scenario_v2(trial)
    sf = lib.slip_fn_v2(onset, level)
    seed = 200000 + trial
    d = rt.drive(*rt.ARGS, seed=seed, noise=True, slip=sf)
    for c in range(len(NAMES)):
        dm = modified(d, c, trial)
        b = Brain3()
        sensor = LandmarkSensor(LM, config.LANDMARK_FIX_STD, seed)
        fixes = []
        for i in range(rt.N_STEPS):
            r = sensor.read(d["x"][i])
            b.process(dm, i, fix=None if r is None else r[1])
            if r is not None:
                fixes.append((d["t"][i], b.nis_list[-1]))
        err = np.hypot(b.est_x - d["x"], b.est_y - d["y"])
        R = res[c]
        R["final"].append(err[-1])
        R["frac"].append(float(np.mean(err > config.ERROR_LIMIT)))
        R["nis"].extend(b.nis_list)
        R["nfix"].append(len(fixes))
        R["flagged"].append(any(n > LIMIT for _, n in fixes))
        if c == 2:
            tf = fault_time(trial)
            post = [n > LIMIT for t, n in fixes if t > tf]
            R["post_has_fix"].append(len(post) > 0)
            R["post_flagged"].append(any(post))
    if (trial - FIRST + 1) % 10 == 0:
        print("done", trial - FIRST + 1, "of", N, flush=True)

print()
print("TABLE 1 (per fix)")
print("condition              final err | trials>0.5 m | time err>0.5 m | fixes/trial | fixes NIS>6.63 | median NIS")
for c, name in enumerate(NAMES):
    r = res[c]
    nis = np.array(r["nis"]) if r["nis"] else np.array([np.nan])
    print(f"{name:22s} {np.mean(r['final']):8.3f}   {sum(e > 0.5 for e in r['final']):5d} of {N}"
          f"     {np.mean(r['frac']):8.3f}        {np.mean(r['nfix']):6.2f}        "
          f"{float(np.mean(nis > LIMIT)):8.3f}        {np.median(nis):8.2f}")

print()
print("TABLE 2 (per trial)")
print("condition              trials flagged | wrong trials | wrong NOT flagged (missed) | right AND flagged")
for c, name in enumerate(NAMES):
    r = res[c]
    wrong = np.array([e > 0.5 for e in r["final"]])
    flag = np.array(r["flagged"])
    n_wrong = int(wrong.sum())
    n_right = int((~wrong).sum())
    missed = int((wrong & ~flag).sum())
    false_a = int((~wrong & flag).sum())
    print(f"{name:22s} {int(flag.sum()):6d} of {N}      {n_wrong:5d}         "
          f"{missed:5d} of {n_wrong:<5d}               {false_a:5d} of {n_right}")

has = np.array(res[2]["post_has_fix"])
pf = np.array(res[2]["post_flagged"])
print()
print("FAULT only: trials with at least one fix after the fault =", int(has.sum()),
      "| flagged among them =", int((has & pf).sum()))