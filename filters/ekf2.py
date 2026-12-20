import numpy as np


class EKF2:
    """State: [x, y, heading, speed, gyro_bias, k].
    k = true distance / encoder distance (1.0 = no slip).
    The idler wheel measures true distance, so k can be estimated."""

    def __init__(self, dt, q_heading, q_pos, q_bias, p0_bias, q_k, p0_k, r_idler):
        self.dt = dt
        self.x = np.zeros(6)
        self.x[5] = 1.0
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-4, p0_bias, p0_k])
        self.Q = np.diag([q_pos, q_pos, q_heading, 1e-4, q_bias, q_k])
        self.r_idler = r_idler

    def predict(self, gyro, enc_dist):
        """gyro: turn rate reading (rad/s). enc_dist: average drive-wheel distance this step (m)."""
        dt = self.dt
        px, py, th, v, b, k = self.x

        w = gyro - b
        d = k * enc_dist                     # distance the robot really moved
        v_new = d / dt
        th_new = th + w * dt
        px_new = px + d * np.cos(th)
        py_new = py + d * np.sin(th)

        F = np.eye(6)
        F[0, 2] = -d * np.sin(th)
        F[1, 2] = d * np.cos(th)
        F[0, 5] = enc_dist * np.cos(th)
        F[1, 5] = enc_dist * np.sin(th)
        F[2, 4] = -dt
        F[3, 3] = 0.0
        F[3, 5] = enc_dist / dt

        self.x = np.array([px_new, py_new, th_new, v_new, b, k])
        self.P = F @ self.P @ F.T + self.Q

    def update_idler(self, z, enc_dist):
        """z: idler distance this step (m). enc_dist: drive-encoder distance this step (m).
        Skipped when the robot is almost stopped, because k is then not observable."""
        if enc_dist < 1e-4:
            return np.nan
        k = self.x[5]
        H = np.zeros((1, 6))
        H[0, 5] = enc_dist
        residual = z - k * enc_dist
        S = (H @ self.P @ H.T)[0, 0] + self.r_idler
        K = (self.P @ H.T) / S
        self.x = self.x + (K * residual).ravel()
        self.P = (np.eye(6) - K @ H) @ self.P
        return residual

    def update_tof_straight(self, z, side, half_width, R):
        """ToF update for a straight tunnel. z: distance (nan = no reading).
        side: +1 left wall, -1 right wall."""
        if np.isnan(z):
            return np.nan, np.nan
        px, py, th, v, b, k = self.x
        c = np.cos(th)
        s = np.sin(th)
        H = np.zeros((1, 6))
        if side > 0:
            h = (half_width - py) / c
            H[0, 1] = -1.0 / c
            H[0, 2] = (half_width - py) * s / c ** 2
        else:
            h = (half_width + py) / c
            H[0, 1] = 1.0 / c
            H[0, 2] = (half_width + py) * s / c ** 2
        residual = z - h
        S = (H @ self.P @ H.T)[0, 0] + R
        K = (self.P @ H.T) / S
        self.x = self.x + (K * residual).ravel()
        self.P = (np.eye(6) - K @ H) @ self.P
        return residual, S

    def update_landmark(self, z, R):
        """Landmark fix of the along-tunnel position x (straight tunnel only).
        z: measured x (m). R: fix noise variance (m^2).
        The fix is always applied. Returns (residual, S, nis)."""
        H = np.zeros((1, 6))
        H[0, 0] = 1.0
        residual = z - self.x[0]
        S = (H @ self.P @ H.T)[0, 0] + R
        nis = residual ** 2 / S
        K = (self.P @ H.T) / S
        self.x = self.x + (K * residual).ravel()
        self.P = (np.eye(6) - K @ H) @ self.P
        return residual, S, nis