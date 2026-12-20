import sys, os, math, csv
sys.path.insert(0, r"D:\neuronav_sim")

import numpy as np
from controller import Supervisor
import config
from sim.rng import make_rng
from sim.sensors import Encoder
from filters.ekf2 import EKF2
from neuronav.confidence import confidence

SLIP_LEVEL = 0.8
SLIP_START = 20.0     # seconds
CMD = 4.0
MAX_TIME = 150.0      # safety stop
WHEEL_R = 0.0205      # e-puck wheel radius, m
X_END = 2.5

robot = Supervisor()
TS = int(robot.getBasicTimeStep())
dt = TS / 1000.0

lm = robot.getDevice("left wheel motor")
rm = robot.getDevice("right wheel motor")
lm.setPosition(float("inf"))
rm.setPosition(float("inf"))
le = robot.getDevice("left wheel sensor")
re = robot.getDevice("right wheel sensor")
le.enable(TS)
re.enable(TS)
gyro = robot.getDevice("gyro")
gyro.enable(TS)

me = robot.getSelf()

# ---- scene: floor marks and two estimate markers, added from the controller ----
children = robot.getRoot().getField("children")


def add(text):
    children.importMFNodeFromString(-1, text)
    return children.getMFNode(children.getCount() - 1)


for xm in (-2, -1, 0, 1, 2):
    add("Solid { translation %d 0 0.002 children [ Shape { appearance PBRAppearance "
        "{ baseColor 1 1 1 roughness 1 metalness 0 } geometry Box { size 0.02 0.4 0.002 } } ] }" % xm)


def sphere(rgb):
    return add("Solid { translation 0 0 0.15 children [ Shape { appearance PBRAppearance "
               "{ baseColor %s emissiveColor %s roughness 1 metalness 0 } "
               "geometry Sphere { radius 0.035 } } ] }" % (rgb, rgb))


dr_node = sphere("1 0 0")
v2_node = sphere("0 1 0")
dr_tr = dr_node.getField("translation")
v2_tr = v2_node.getField("translation")

# ---- estimators ----
rng = make_rng(4242)
idler_scale = 1.0 + rng.normal(0.0, config.IDLER_SCALE_STD)
idler = Encoder(config.IDLER_RADIUS, config.IDLER_TICKS_PER_REV)
ekf = EKF2(dt, config.EKF_Q_HEADING, config.EKF_Q_POS, config.EKF_Q_BIAS,
           config.EKF_P0_BIAS, config.EKF2_Q_K, config.EKF2_P0_K, config.EKF2_R_IDLER)

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "log_live.csv")
f = open(path, "w", newline="")
w = csv.writer(f)
w.writerow(["t", "true_x", "dr_x", "v2_x", "k", "conf", "slip"])

prev_l = prev_r = prev_x = None
x0 = None
dr_dist = 0.0

while robot.step(TS) != -1:
    t = robot.getTime()
    s = SLIP_LEVEL if t >= SLIP_START else 1.0

    # the robot really moves slower after slip starts
    lm.setVelocity(CMD * s)
    rm.setVelocity(CMD * s)

    p = me.getPosition()
    if x0 is None:
        x0 = p[0]
        prev_x = p[0]
        prev_l, prev_r = le.getValue(), re.getValue()

    # encoders keep reporting as if the robot ran at full speed
    el, er = le.getValue(), re.getValue()
    enc_dist = ((el - prev_l) + (er - prev_r)) / 2.0 / s * WHEEL_R
    prev_l, prev_r = el, er
    dr_dist += enc_dist

    # modelled idler: true distance moved, with scale error and tick quantisation
    true_step = p[0] - prev_x
    prev_x = p[0]
    idler_dist = idler.read(true_step * idler_scale)

    g = gyro.getValues()
    ekf.predict(g[2], enc_dist)
    ekf.update_idler(idler_dist, enc_dist)

    P2 = ekf.P.copy()
    P2[1, 1] = 0.0                      # along-track only: ignore the unobserved y
    conf = confidence(P2, config.ERROR_LIMIT)

    true_d = p[0] - x0
    dr_x = x0 + dr_dist
    v2_x = x0 + ekf.x[0]
    dr_tr.setSFVec3f([dr_x, 0.06, 0.15])
    v2_tr.setSFVec3f([v2_x, -0.06, 0.15])

    robot.setLabel(0, "t = %.1f s   true = %.2f m" % (t, true_d), 0.02, 0.02, 0.07, 0xFFFFFF, 0.0, "Arial")
    robot.setLabel(1, "RED  encoders only: error %+.2f m" % (dr_dist - true_d), 0.02, 0.09, 0.07, 0xFF4040, 0.0, "Arial")
    robot.setLabel(2, "GREEN v2 (idler):  error %+.2f m" % (ekf.x[0] - true_d), 0.02, 0.16, 0.07, 0x40FF40, 0.0, "Arial")
    robot.setLabel(3, "slip scale k = %.2f   confidence = %.2f" % (ekf.x[5], conf), 0.02, 0.23, 0.07, 0xFFFF40, 0.0, "Arial")

    w.writerow([t, p[0], dr_x, v2_x, ekf.x[5], conf, s])
    if p[0] > X_END or t > MAX_TIME:
        break

lm.setVelocity(0.0)
rm.setVelocity(0.0)
f.close()