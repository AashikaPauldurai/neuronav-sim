import numpy as np

class Robot:
    """Two-wheel robot on a flat floor. Stores the TRUE state only."""

    def __init__(self, x=0.0, y=0.0, heading=0.0):
        self.x = x
        self.y = y
        self.heading = heading   # radians, 0 = facing +x direction

    def step(self, v_left, v_right, wheel_base, dt):
        """Move one time step. v_left and v_right are wheel speeds in m/s."""
        v = (v_left + v_right) / 2.0                  # forward speed
        w = (v_right - v_left) / wheel_base           # turn rate, rad/s
        self.x += v * np.cos(self.heading) * dt
        self.y += v * np.sin(self.heading) * dt
        self.heading += w * dt