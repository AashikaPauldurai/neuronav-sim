import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from sim.tunnel import StraightTunnel

t = StraightTunnel(half_width=1.0)
L = np.pi / 2      # left sensor angle
Rt = -np.pi / 2    # right sensor angle

print("A centre:       left, right =", t.tof(0, 0.0, 0.0, L), t.tof(0, 0.0, 0.0, Rt))
print("B shifted y=0.3: left, right =", t.tof(0, 0.3, 0.0, L), t.tof(0, 0.3, 0.0, Rt))
print("C tilted 0.3 rad: left =", t.tof(0, 0.0, 0.3, L))
print("   expected for C =", 1.0 / np.cos(0.3))