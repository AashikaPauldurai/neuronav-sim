import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
import v2_lib as lib
from neuronav.confidence import confidence


class Brain3(lib.Brain2):
    """v2 plus landmark fixes. Confidence is NOT changed in this step."""

    def __init__(self, use_behaviour=False):
        super().__init__(use_behaviour=use_behaviour)
        self.R_fix = config.LANDMARK_FIX_STD ** 2
        self.nis_list = []

    def process(self, out, i, fix=None):
        super().process(out, i)
        if fix is not None:
            _, _, nis = self.ekf.update_landmark(fix, self.R_fix)
            self.nis_list.append(nis)
            self.conf[i] = confidence(self.ekf.P, config.ERROR_LIMIT)
            self.est_x[i] = self.ekf.x[0]
            self.est_y[i] = self.ekf.x[1]
            self.k[i] = self.ekf.x[5]