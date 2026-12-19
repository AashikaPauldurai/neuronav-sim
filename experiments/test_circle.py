import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import config
from sim.robot import Robot

R = 1.0                                   # circle radius, metres
v = config.SPEED
w = v / R                                 # turn rate, rad/s
v_left = v - w * config.WHEEL_BASE / 2
v_right = v + w * config.WHEEL_BASE / 2

# Start on the circle, facing +y direction so the circle is centred at (-R, 0)
robot = Robot(x=0.0, y=0.0, heading=0.0)

lap_time = 2 * np.pi * R / v
steps = int(round(lap_time / config.DT))

for _ in range(steps):
    robot.step(v_left, v_right, config.WHEEL_BASE, config.DT)

print("steps =", steps)
print("x =", robot.x)
print("y =", robot.y)
print("heading (rad) =", robot.heading, " expected about", 2 * np.pi)
print("distance from start =", np.hypot(robot.x, robot.y))