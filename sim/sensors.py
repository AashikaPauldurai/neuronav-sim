import numpy as np


class Gyro:
    """Gyro with white noise and a slowly wandering bias. Measures turn rate in rad/s."""

    def __init__(self, rng, noise_std, bias_init_std, bias_walk_std, dt):
        self.rng = rng
        self.noise_std = noise_std
        self.bias_walk_std = bias_walk_std
        self.dt = dt
        self.bias = rng.normal(0.0, bias_init_std)

    def read(self, true_turn_rate):
        # bias takes a small random step each time (random walk)
        self.bias += self.rng.normal(0.0, self.bias_walk_std * np.sqrt(self.dt))
        noise = self.rng.normal(0.0, self.noise_std)
        return true_turn_rate + self.bias + noise


class Encoder:
    """Counts wheel ticks. Output distance is quantised to whole ticks."""

    def __init__(self, wheel_radius, ticks_per_rev):
        self.tick_dist = 2 * np.pi * wheel_radius / ticks_per_rev
        self.total_ticks = 0
        self.dist_exact = 0.0

    def read(self, wheel_dist_this_step):
        """Give the distance the wheel turned this step (m). Returns the
        distance the robot THINKS the wheel moved this step (m)."""
        self.dist_exact += wheel_dist_this_step
        new_total = int(np.floor(self.dist_exact / self.tick_dist))
        new_ticks = new_total - self.total_ticks
        self.total_ticks = new_total
        return new_ticks * self.tick_dist


class ToF:
    """Distance sensor with Gaussian noise, random dropout and a maximum range."""

    def __init__(self, rng, noise_std, dropout_prob, max_range):
        self.rng = rng
        self.noise_std = noise_std
        self.dropout_prob = dropout_prob
        self.max_range = max_range

    def read(self, true_distance):
        """Returns a noisy distance in metres, or np.nan if there is no reading."""
        if self.rng.random() < self.dropout_prob:
            return np.nan
        if true_distance > self.max_range:
            return np.nan
        return true_distance + self.rng.normal(0.0, self.noise_std)
        import numpy as np


class Gyro:
    """Gyro with white noise and a slowly wandering bias. Measures turn rate in rad/s."""

    def __init__(self, rng, noise_std, bias_init_std, bias_walk_std, dt):
        self.rng = rng
        self.noise_std = noise_std
        self.bias_walk_std = bias_walk_std
        self.dt = dt
        self.bias = rng.normal(0.0, bias_init_std)

    def read(self, true_turn_rate):
        # bias takes a small random step each time (random walk)
        self.bias += self.rng.normal(0.0, self.bias_walk_std * np.sqrt(self.dt))
        noise = self.rng.normal(0.0, self.noise_std)
        return true_turn_rate + self.bias + noise


class Encoder:
    """Counts wheel ticks. Output distance is quantised to whole ticks."""

    def __init__(self, wheel_radius, ticks_per_rev):
        self.tick_dist = 2 * np.pi * wheel_radius / ticks_per_rev
        self.total_ticks = 0
        self.dist_exact = 0.0

    def read(self, wheel_dist_this_step):
        """Give the distance the wheel turned this step (m). Returns the
        distance the robot THINKS the wheel moved this step (m)."""
        self.dist_exact += wheel_dist_this_step
        new_total = int(np.floor(self.dist_exact / self.tick_dist))
        new_ticks = new_total - self.total_ticks
        self.total_ticks = new_total
        return new_ticks * self.tick_dist


class ToF:
    """Distance sensor with Gaussian noise, random dropout and a maximum range."""

    def __init__(self, rng, noise_std, dropout_prob, max_range):
        self.rng = rng
        self.noise_std = noise_std
        self.dropout_prob = dropout_prob
        self.max_range = max_range

    def read(self, true_distance):
        """Returns a noisy distance in metres, or np.nan if there is no reading."""
        if self.rng.random() < self.dropout_prob:
            return np.nan
        if true_distance > self.max_range:
            return np.nan
        return true_distance + self.rng.normal(0.0, self.noise_std)


class Accel:
    """Forward accelerometer: fixed bias per trial plus white noise. Units m/s^2."""

    def __init__(self, rng, noise_std, bias_std):
        self.rng = rng
        self.noise_std = noise_std
        self.bias = rng.normal(0.0, bias_std)

    def read(self, true_accel):
        return true_accel + self.bias + self.rng.normal(0.0, self.noise_std)