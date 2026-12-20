import numpy as np
from sim.rng import make_rng


class LandmarkSensor:
    """Gives one along-track fix when the TRUE x crosses a landmark.
    fix = landmark position + noise. Own random stream, so drive() draws are unchanged."""

    def __init__(self, positions, noise_std, seed):
        self.positions = list(positions)
        self.noise_std = noise_std
        self.rng = make_rng(seed + 999)
        self.next_idx = 0

    def read(self, true_x):
        """Returns (landmark_position, noisy_fix), or None if no landmark was crossed."""
        if self.next_idx >= len(self.positions):
            return None
        lm = self.positions[self.next_idx]
        if true_x >= lm:
            self.next_idx += 1
            return lm, lm + self.rng.normal(0.0, self.noise_std)
        return None