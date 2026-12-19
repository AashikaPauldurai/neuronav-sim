import numpy as np


class EKF:
    """State: [x, y, heading, speed, gyro_bias]."""

    def __init__(self, dt, q_heading, q_pos, q_bias, p0_bias):
        self.dt = dt
        self.x = np.zeros(5)
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-4, p0_bias])
        self.Q = np.diag([q_pos, q_pos, q_heading, 1e-4, q_bias])

    def predict(self, gyro, enc_dist):
        """gyro: turn rate reading (rad/s). enc_dist: average wheel distance this step (m)."""
        dt = self.dt
        px, py, th, v, b = self.x

        w = gyro - b
        v_new = enc_dist / dt
        th_new = th + w * dt
        px_new = px + v_new * np.cos(th) * dt
        py_new = py + v_new * np.sin(th) * dt

        F = np.eye(5)
        F[0, 2] = -v_new * np.sin(th) * dt
        F[1, 2] = v_new * np.cos(th) * dt
        F[2, 4] = -dt
        F[0, 3] = 0.0
        F[1, 3] = 0.0
        F[3, 3] = 0.0

        self.x = np.array([px_new, py_new, th_new, v_new, b])
        self.P = F @ self.P @ F.T + self.Q

    def update_tof_straight(self, z, side, half_width, R):
        """ToF update for a straight tunnel.
        z: measured distance (nan = no reading). side: +1 left wall, -1 right wall.
        Returns (residual, S) or (nan, nan) if skipped."""
        if np.isnan(z):
            return np.nan, np.nan
        px, py, th, v, b = self.x
        c = np.cos(th)
        s = np.sin(th)
        if side > 0:
            h = (half_width - py) / c
            H = np.array([[0.0, -1.0 / c, (half_width - py) * s / c ** 2, 0.0, 0.0]])
        else:
            h = (half_width + py) / c
            H = np.array([[0.0, 1.0 / c, (half_width + py) * s / c ** 2, 0.0, 0.0]])
        residual = z - h
        S = (H @ self.P @ H.T)[0, 0] + R
        K = (self.P @ H.T) / S
        self.x = self.x + (K * residual).ravel()
        self.P = (np.eye(5) - K @ H) @ self.P
        return residual, S

    def along_track_cov(self, extra_std):
        """Return a copy of P with extra variance added along the direction of travel.
        P itself is not changed. Used to report doubt after a slip flag."""
        th = self.x[2]
        u = np.array([np.cos(th), np.sin(th)])
        P2 = self.P.copy()
        P2[0:2, 0:2] += (extra_std ** 2) * np.outer(u, u)
        return P2