import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.tunnel import StraightTunnel, CurvedTunnel
from sim.run import drive

# Straight tunnel, 20 s at 0.3 m/s = 6 m
d1 = drive(StraightTunnel(1.0), config.SPEED, 0.0, 20.0, config.DT, config.WHEEL_BASE)
print("STRAIGHT: final x, y =", d1["x"][-1], d1["y"][-1])
print("          ToF left/right range =", d1["tof_left"].min(), d1["tof_left"].max(),
      d1["tof_right"].min(), d1["tof_right"].max())

# Curved tunnel, Rc = 5 m, turn rate = v / Rc
Rc = 5.0
d2 = drive(CurvedTunnel(Rc, 1.0), config.SPEED, config.SPEED / Rc, 20.0, config.DT, config.WHEEL_BASE)
dist_from_centre = np.hypot(d2["x"], d2["y"] - Rc)
print("CURVED:   distance from bend centre, min/max =", dist_from_centre.min(), dist_from_centre.max())
print("          ToF left range =", d2["tof_left"].min(), d2["tof_left"].max())