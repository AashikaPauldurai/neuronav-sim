# config.py: all settings live here

SEED = 42

# Time
DT = 0.02            # time step, seconds (50 Hz)

# Robot
WHEEL_BASE = 0.20    # metres between wheels
SPEED = 0.30         # forward speed, m/s

# Experiment
N_TRIALS = 100
ERROR_LIMIT = 0.5    # metres, "truly wrong" threshold
# Gyro noise (MPU6050-like), all in rad/s
GYRO_NOISE_STD = 0.00062        # white noise per reading
GYRO_BIAS_INIT_STD = 0.003      # starting bias, about 0.17 deg/s
GYRO_BIAS_WALK_STD = 0.00002    # bias random-walk step size per sqrt(second)
# Encoders
WHEEL_RADIUS = 0.03        # metres
TICKS_PER_REV = 360        # encoder resolution
# ToF (VL53L1X-like)
TOF_NOISE_STD = 0.015       # metres
TOF_DROPOUT_PROB = 0.02     # chance a reading is missing
TOF_MAX_RANGE = 3.6         # metres, beyond this the sensor returns nothing
# EKF settings (decided now, before experiments)
EKF_Q_HEADING = 1e-7     # process noise on heading per step
EKF_Q_POS = 1e-6         # process noise on x and y per step
EKF_Q_BIAS = 1e-10       # process noise on bias per step
EKF_P0_BIAS = 1e-5       # starting uncertainty of bias (variance)
EKF_TOF_R = 0.015 ** 2     # ToF measurement variance (m^2), matches TOF_NOISE_STD
# Accelerometer (MPU6050-like), m/s^2
ACC_NOISE_STD = 0.028
ACC_BIAS_STD = 0.05
# Slip handling (decided before experiments)
SLIP_UNCERTAINTY_FRAC = 0.1    # assume up to 10% distance error after a slip flag
# Idler wheel (v2): free-rolling, measures true distance, with assumed errors
IDLER_RADIUS = 0.02
IDLER_TICKS_PER_REV = 360
IDLER_SCALE_STD = 0.01      # fixed per-trial scale error, 1 percent

# EKF v2 (fixed before the development run)
EKF2_Q_K = 1e-5            # random-walk variance of the slip scale per step
EKF2_P0_K = 1e-2           # starting variance of the slip scale
EKF2_R_IDLER = (2e-4) ** 2  # idler distance noise per step, m^2 (assumption)

LANDMARK_FIX_STD = 0.05
LANDMARK_NIS_LIMIT = 6.63
