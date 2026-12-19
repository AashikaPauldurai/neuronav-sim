import numpy as np

def make_rng(seed):
    """The same seed always gives the same random numbers."""
    return np.random.default_rng(seed)