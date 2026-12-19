import numpy as np


def confidence(P, error_limit):
    """Probability that the true position error is below error_limit (m),
    assuming a 2D Gaussian error. Uses the larger of Pxx and Pyy (cautious)."""
    var = max(P[0, 0], P[1, 1])
    if var <= 0:
        return 1.0
    return float(1.0 - np.exp(-error_limit ** 2 / (2.0 * var)))