import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.rng import make_rng

rng = make_rng(config.SEED)
numbers = rng.normal(0, 1, 5)
print("Random numbers:", numbers)

np.save("results/test_numbers.npy", numbers)
print("Saved to results/test_numbers.npy")
