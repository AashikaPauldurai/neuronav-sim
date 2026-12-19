import numpy as np


class SlipOnsetDetector:
    """Flags a sudden acceleration change (slip onset) using a sliding window.
    The bias is estimated from the first calib_steps readings, then frozen."""

    def __init__(self, calib_steps, window_steps, threshold_sigma):
        self.calib_steps = calib_steps
        self.window = window_steps
        self.k = threshold_sigma
        self.calib = []
        self.bias = None
        self.sigma = None
        self.buf = []

    def update(self, acc):
        """Feed one accelerometer reading. Returns True if slip onset is flagged."""
        if self.bias is None:
            self.calib.append(acc)
            if len(self.calib) >= self.calib_steps:
                self.bias = float(np.mean(self.calib))
                self.sigma = float(np.std(self.calib))
            return False
        self.buf.append(acc - self.bias)
        if len(self.buf) > self.window:
            self.buf.pop(0)
        return abs(min(self.buf, key=abs) if False else max(self.buf, key=abs)) > self.k * self.sigma