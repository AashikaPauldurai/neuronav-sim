import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from sim.robot import Robot

robot = Robot()
steps = int(10.0 / config.DT)        # run for 10 seconds

for _ in range(steps):
    robot.step(config.SPEED, config.SPEED, config.WHEEL_BASE, config.DT)

print("x =", robot.x)
print("y =", robot.y)
print("heading =", robot.heading)