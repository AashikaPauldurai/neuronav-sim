import numpy as np


class StraightTunnel:
    """Straight tunnel along the x axis. Walls at y = +half_width and y = -half_width."""

    def __init__(self, half_width=1.0):
        self.half_width = half_width

    def tof(self, x, y, heading, sensor_angle):
        """True distance to the wall along a ray.
        sensor_angle is relative to the robot heading (+90 deg = left, -90 deg = right).
        Returns np.inf if the ray never hits a wall."""
        a = heading + sensor_angle
        s = np.sin(a)
        if s > 1e-9:                              # ray goes towards the left wall
            return (self.half_width - y) / s
        if s < -1e-9:                             # ray goes towards the right wall
            return (-self.half_width - y) / s
        return np.inf                             # ray parallel to the walls


class CurvedTunnel:
    """Tunnel that bends as a circular arc. Centre of the bend is at (0, R_c).
    The robot starts at (0, 0) facing +x, so the centreline passes through the origin.
    Walls are circles of radius R_c - half_width (inner) and R_c + half_width (outer)."""

    def __init__(self, centre_radius=5.0, half_width=1.0):
        self.Rc = centre_radius
        self.hw = half_width
        self.cx = 0.0
        self.cy = centre_radius

    def _hit_circle(self, x, y, a, radius):
        """Smallest positive distance along the ray from a point to a circle, or inf."""
        dx, dy = np.cos(a), np.sin(a)
        fx, fy = x - self.cx, y - self.cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - radius * radius
        disc = b * b - c
        if disc < 0:
            return np.inf
        root = np.sqrt(disc)
        hits = [t for t in (-b - root, -b + root) if t > 1e-9]
        return min(hits) if hits else np.inf

    def tof(self, x, y, heading, sensor_angle):
        a = heading + sensor_angle
        d_inner = self._hit_circle(x, y, a, self.Rc - self.hw)
        d_outer = self._hit_circle(x, y, a, self.Rc + self.hw)
        return min(d_inner, d_outer)