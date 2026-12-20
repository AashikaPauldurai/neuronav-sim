from controller import Supervisor
import math, csv, os

robot = Supervisor()
TS = int(robot.getBasicTimeStep())

lm = robot.getDevice("left wheel motor")
rm = robot.getDevice("right wheel motor")
lm.setPosition(float("inf"))
rm.setPosition(float("inf"))

le = robot.getDevice("left wheel sensor")
re = robot.getDevice("right wheel sensor")
le.enable(TS)
re.enable(TS)

gyro = robot.getDevice("gyro")
acc = robot.getDevice("accelerometer")
gyro.enable(TS)
acc.enable(TS)

me = robot.getSelf()
CMD = 4.0

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "log.csv")
f = open(path, "w", newline="")
w = csv.writer(f)
w.writerow(["t", "true_x", "true_y", "heading", "true_vx",
            "enc_left", "enc_right", "gyro_z", "acc_x", "acc_y"])

while robot.step(TS) != -1:
    lm.setVelocity(CMD)
    rm.setVelocity(CMD)
    p = me.getPosition()
    R = me.getOrientation()
    v = me.getVelocity()
    g = gyro.getValues()
    a = acc.getValues()
    w.writerow([robot.getTime(), p[0], p[1], math.atan2(R[3], R[0]), v[0],
                le.getValue(), re.getValue(), g[2], a[0], a[1]])
    if p[0] > 2.5:
        break

lm.setVelocity(0.0)
rm.setVelocity(0.0)
f.close()