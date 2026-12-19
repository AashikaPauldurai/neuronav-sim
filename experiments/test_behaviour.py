import sys, os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from neuronav.behaviour import speed_scale

for c in (1.0, 0.8, 0.7999, 0.5, 0.4, 0.3999, 0.0):
    print("confidence", c, "-> speed scale", speed_scale(c))