import numpy as np
from sim.robot import Robot
from sim.sensors import Gyro, Encoder, ToF, Accel
from sim.rng import make_rng
import config


def drive(tunnel, v, turn_rate, duration, dt, wheel_base, seed,
          noise=True, slip=1.0, controller=None):
    """Drive and store the TRUE state and the NOISY sensor readings.
    slip: a number or a function of time t. 1.0 = no slip.
    controller: None = fixed speed v. Otherwise controller(i, out) -> speed scale,
        called before step i with the readings stored so far (rows 0 to i-1)."""
    rng = make_rng(seed)
    robot = Robot()
    n = int(round(duration / dt))
    slip_fn = slip if callable(slip) else (lambda t: slip)

    if noise:
        gyro = Gyro(rng, config.GYRO_NOISE_STD, config.GYRO_BIAS_INIT_STD,
                    config.GYRO_BIAS_WALK_STD, dt)
        tof_l = ToF(rng, config.TOF_NOISE_STD, config.TOF_DROPOUT_PROB, config.TOF_MAX_RANGE)
        tof_r = ToF(rng, config.TOF_NOISE_STD, config.TOF_DROPOUT_PROB, config.TOF_MAX_RANGE)
        acc = Accel(rng, config.ACC_NOISE_STD, config.ACC_BIAS_STD)
    else:
        gyro = Gyro(rng, 0.0, 0.0, 0.0, dt)
        tof_l = ToF(rng, 0.0, 0.0, config.TOF_MAX_RANGE)
        tof_r = ToF(rng, 0.0, 0.0, config.TOF_MAX_RANGE)
        acc = Accel(rng, 0.0, 0.0)
    enc_l = Encoder(config.WHEEL_RADIUS, config.TICKS_PER_REV)
    enc_r = Encoder(config.WHEEL_RADIUS, config.TICKS_PER_REV)

    # v2 idler: its own random stream, so v1 draws are unchanged
    idler_rng = make_rng(seed + 777)
    idler_scale = 1.0 + (idler_rng.normal(0.0, config.IDLER_SCALE_STD) if noise else 0.0)
    idler = Encoder(config.IDLER_RADIUS, config.IDLER_TICKS_PER_REV)

    keys = ["t", "x", "y", "heading", "gyro", "acc", "enc_l", "enc_r",
            "tof_left", "tof_right", "slip", "scale", "idler"]
    out = {k: np.zeros(n) for k in keys}

    prev_speed = v

    for i in range(n):
        scale = 1.0 if controller is None else controller(i, out)
        v_cmd = v * scale
        v_left = v_cmd - turn_rate * scale * wheel_base / 2
        v_right = v_cmd + turn_rate * scale * wheel_base / 2

        t_now = i * dt
        s = slip_fn(t_now)
        robot.step(v_left * s, v_right * s, wheel_base, dt)
        out["t"][i] = (i + 1) * dt
        out["x"][i], out["y"][i], out["heading"][i] = robot.x, robot.y, robot.heading
        out["slip"][i] = s
        out["scale"][i] = scale

        true_speed = v_cmd * s
        true_acc = (true_speed - prev_speed) / dt
        prev_speed = true_speed

        out["gyro"][i] = gyro.read(turn_rate * scale * s)
        out["acc"][i] = acc.read(true_acc)
        out["enc_l"][i] = enc_l.read(v_left * dt)
        out["enc_r"][i] = enc_r.read(v_right * dt)
        out["idler"][i] = idler.read(true_speed * dt * idler_scale)
        out["tof_left"][i] = tof_l.read(tunnel.tof(robot.x, robot.y, robot.heading, np.pi / 2))
        out["tof_right"][i] = tof_r.read(tunnel.tof(robot.x, robot.y, robot.heading, -np.pi / 2))

    return out