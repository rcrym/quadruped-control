# CONSTANTS.py is for things that never change

import math

import numpy as np

# Hardware constants
GEAR_RATIO = 8.0

# Link lengths [m]
L1 = 79.5 / 1000
L2 = 120.0 / 1000
L3 = 120.0 / 1000

# Positive X Y displacement from hip origin to foot nominal stance. Negate when needed
HIP_TO_FOOT_NOMINAL = [0.0, L1, -240.0 / math.sqrt(2) / 1000]

# Positive X Y displacement from robot torso origin to hip origin. Negate when needed
ORIGIN_TO_HIP = [119.50 / 1000, 57.50 / 1000, 0.0]
