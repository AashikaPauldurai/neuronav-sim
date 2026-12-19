import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from sim.tunnel import CurvedTunnel

t = CurvedTunnel(centre_radius=5.0, half_width=1.0)
L = np.pi / 2
Rt = -np.pi / 2

# Robot on the centreline at the start, facing +x. The bend turns LEFT,
# so the left wall is the INNER wall (radius 4) and the right wall is OUTER (radius 6).
print("A start: left, right =", t.tof(0, 0.0, 0.0, L), t.tof(0, 0.0, 0.0, Rt))

# Robot 90 degrees round the bend: position (5, 5), heading +y (pi/2).
print("B quarter: left, right =", t.tof(5.0, 5.0, np.pi / 2, L), t.tof(5.0, 5.0, np.pi / 2, Rt))