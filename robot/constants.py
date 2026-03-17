import math

# Hardware constants
GEAR_RATIO = 8.0

# Link lengths [mm]
L1 = 79.5
L2 = 120.0
L3 = 120.0

LEG_HOME = ( # home position in leg frame. same for all legs
    0.0,  # x (mm)
    L1,  # y (mm)
    -240.0 / math.sqrt(2),  # z (mm)
)