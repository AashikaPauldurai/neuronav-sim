import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from filters.ekf2 import EKF2

R = config.LANDMARK_FIX_STD ** 2


def make():
    return EKF2(config.DT, config.EKF_Q_HEADING, config.EKF_Q_POS, config.EKF_Q_BIAS,
                config.EKF_P0_BIAS, config.EKF2_Q_K, config.EKF2_P0_K, config.EKF2_R_IDLER)


# A. Filter is 0.5 m off but unsure (std 0.5): the fix should pull it back
e = make()
e.x[0] = 6.5
e.P[0, 0] = 0.25
r, S, nis = e.update_landmark(6.0, R)
print("A unsure : x after =", round(e.x[0], 4), " P00 after =", round(e.P[0, 0], 5), " NIS =", round(nis, 2))

# B. Filter is 0.5 m off but very sure (std 0.001): NIS must be huge
e = make()
e.x[0] = 6.5
e.P[0, 0] = 1e-6
r, S, nis = e.update_landmark(6.0, R)
print("B overconfident: x after =", round(e.x[0], 4), " NIS =", round(nis, 1), " flagged =", nis > config.LANDMARK_NIS_LIMIT)

# C. Filter is 0.05 m off with matching std: NIS about 1, not flagged
e = make()
e.x[0] = 6.05
e.P[0, 0] = 0.05 ** 2
r, S, nis = e.update_landmark(6.0, R)
print("C consistent: NIS =", round(nis, 2), " flagged =", nis > config.LANDMARK_NIS_LIMIT)

# D. Other states untouched in size, P stays symmetric
print("D P symmetric:", np.allclose(e.P, e.P.T), " P00 shrank:", e.P[0, 0] < 0.05 ** 2)