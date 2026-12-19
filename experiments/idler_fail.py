import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng
import v2_lib as lib
import run_trials as rt

FIRST = int(sys.argv[1]) if len(sys.argv) > 1 else 100
N = int(sys.argv[2]) if len(sys.argv) > 2 else 100
W = 250   # 5 s window at 50 Hz


class Brain2Fail(lib.Brain2):
    """Same as v2, but the idler reads zero from step fail_i onwards."""
    def __init__(self, fail_i):
        super().__init__()
        self.fail_i = fail_i

    def process(self, out, i):
        if i >= self.fail_i:
            out["idler"][i] = 0.0
        super().process(out, i)


before, after = [], []
bad_hi, n_hi = 0, 0
final_wrong = 0
dists = []
frac_wrong = []

for t in range(FIRST, FIRST + N):
    onset, level = lib.make_scenario_v2(t)
    tf = make_rng(300000 + t).uniform(20.0, 40.0)
    fi = int(tf / lib.DT)
    sf = lib.slip_fn_v2(onset, level)

    b = Brain2Fail(fi)
    d = rt.drive(*rt.ARGS, seed=200000 + t, noise=True, slip=sf, controller=b.controller)
    for i in range(b.last + 1, rt.N_STEPS):
        b.process(d, i)

    err = np.hypot(b.est_x - d["x"], b.est_y - d["y"])
    before.append(b.conf[fi - W:fi].mean())
    after.append(b.conf[fi:fi + W].mean())
    post = slice(fi, rt.N_STEPS)
    hi = b.conf[post] >= 0.8
    n_hi += hi.sum()
    bad_hi += (hi & (err[post] > config.ERROR_LIMIT)).sum()
    final_wrong += err[-1] > config.ERROR_LIMIT
    dists.append(d["x"][-1])
    frac_wrong.append((err[post] > config.ERROR_LIMIT).mean())

before = np.array(before)
after = np.array(after)
print("mean confidence 5 s BEFORE failure:", round(before.mean(), 3))
print("mean confidence 5 s AFTER  failure:", round(after.mean(), 3))
print("trials where confidence dropped:", int((after < before).sum()), "of", N)
print("post-failure samples with confidence >= 0.8:", int(n_hi))
print("  of those, error > 0.5 m:", int(bad_hi),
      "(fraction %.3f)" % (bad_hi / max(n_hi, 1)))
print("mean time with error > 0.5 m after failure:", round(float(np.mean(frac_wrong)), 3))
print("trials with final error > 0.5 m:", int(final_wrong), "of", N)
print("mean distance (m):", round(float(np.mean(dists)), 1))