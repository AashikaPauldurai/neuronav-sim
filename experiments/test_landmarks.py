import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel
from sim.run import drive
from sim.landmarks import LandmarkSensor

args = (StraightTunnel(1.0), config.SPEED, 0.0, 60.0, config.DT, config.WHEEL_BASE)
LM = (6.0, 12.0, 18.0)

# A. No slip: the robot travels 18 m in 60 s
d = drive(*args, seed=config.SEED, noise=True, slip=1.0)
s = LandmarkSensor(LM, 0.05, config.SEED)
events = []
for i in range(len(d["t"])):
    r = s.read(d["x"][i])
    if r is not None:
        events.append((round(d["t"][i], 2), r[0], round(r[1], 3)))
print("A no slip: fixes (time, landmark, fix) =", events)

# B. Slip 0.8 from the start: travels 14.4 m, so the 18 m landmark is never reached
d2 = drive(*args, seed=config.SEED, noise=True, slip=0.8)
s2 = LandmarkSensor(LM, 0.05, config.SEED)
n2 = sum(1 for i in range(len(d2["t"])) if s2.read(d2["x"][i]) is not None)
print("B slip 0.8: number of fixes =", n2, " final true x =", round(d2["x"][-1], 2))

# C. Same seed twice gives the same fixes
sa = LandmarkSensor(LM, 0.05, 7)
sb = LandmarkSensor(LM, 0.05, 7)
fa = [sa.read(x) for x in (6.1, 12.1, 18.1)]
fb = [sb.read(x) for x in (6.1, 12.1, 18.1)]
print("C repeatable:", fa == fb)

# D. Fix noise std over many draws
sd = np.std([LandmarkSensor((6.0,), 0.05, k).read(6.1)[1] - 6.0 for k in range(2000)])
print("D fix noise std =", round(sd, 4), " (set 0.05)")