# CONFIG.py is for anything that we could possibly want to change

import math
import numpy as np
from robot.constants import HIP_TO_FOOT_NOMINAL, ORIGIN_TO_HIP


# this is if you want to run the loop but print target ang pos and ang vel
# commands will NOT be cycled by transport
SIMULATED_MODE = False

# request to read from imu
IMU_READ_IN_CYCLE = True

PEE_MODE = False

# apply imu balance correction
BALANCE_MODE = False

# print IMU Data
DEBUG_IMU = True

# print foot positions
DEBUG_FOOT_POSITIONS = True

# switches from hardcoded vel and omega commands to keyboard control
KEYBOARD_MODE = False

LIN_VEL_MAX = np.array(
    [0.8, 0.8, 0.01]
)  # applied [vx, vy, vz] in [m/s] for keyboard controls
ROT_VEL_MAX = np.array(
    [0.05, 0.05, 2.0]
)  # applied [roll, pitch, yaw] in [rad/s] for keyboard controls

ATTITUDE_MODE = True

ATTITUDE_MAX = np.array(
    [45, 45] # roll pitch
)

IMU_BALANCE_STIFFNESS = 0.1  # TODO do like (robot_quat - imu_quat) * IMU_BALANCE_STIFFNESS * dt or some shit

# Actuator parameters
ACCEL_LIMIT = 100.0
VEL_LIMIT = 1000.0
MAX_TORQUE = 5.0
WATCHDOG_TIMEOUT = 0.5
# Software parameters
CONTROL_LOOP_HZ = 200

LEGS_CONFIG = {
    "FL": {
        "motor_ids": (1, 2, 3),
        "limits": (
            (-math.radians(60), 0),
            (-math.radians(180), 0),
            (0, math.radians(105)),
        ),
        "gait_offset": 0.0,
        "nominal_pos_body_frame": (
            +ORIGIN_TO_HIP[0] + HIP_TO_FOOT_NOMINAL[0] - 0.02,
            -ORIGIN_TO_HIP[1] - HIP_TO_FOOT_NOMINAL[1] + 0.00,
            +ORIGIN_TO_HIP[2] + HIP_TO_FOOT_NOMINAL[2],
        ),
        "origin_to_hip": (+ORIGIN_TO_HIP[0], -(ORIGIN_TO_HIP[1]), +ORIGIN_TO_HIP[2]),
        "theta_sign_flips": (1, 1, 1),
        "y_sign_flip": -1,
        "offsets": (-math.pi / 6, -math.pi / 4, +math.radians(57.37)),
    },
    "FR": {
        "motor_ids": (4, 5, 6),
        "limits": (
            (0, math.radians(60)),
            (0, math.radians(180)),
            (-math.radians(105), 0),
        ),
        "gait_offset": 0.5,
        # "nominal_pos": (L, -W, 0.0),
        "nominal_pos_body_frame": (
            +ORIGIN_TO_HIP[0] + HIP_TO_FOOT_NOMINAL[0] - 0.02,
            +ORIGIN_TO_HIP[1] + HIP_TO_FOOT_NOMINAL[1] - 0.00,
            +ORIGIN_TO_HIP[2] + HIP_TO_FOOT_NOMINAL[2],
        ),
        "origin_to_hip": (+ORIGIN_TO_HIP[0], +ORIGIN_TO_HIP[1], +ORIGIN_TO_HIP[2]),
        "theta_sign_flips": (-1, -1, -1),
        "y_sign_flip": +1,
        "offsets": (+math.pi / 6, +math.pi / 4, -math.radians(57.37)),
    },
    "RR": {
        "motor_ids": (7, 8, 9),
        "limits": (
            (-math.radians(60), 0),
            (0, math.radians(180)),
            (-math.radians(105), 0),
        ),
        "gait_offset": 0.0,
        "nominal_pos_body_frame": (
            -ORIGIN_TO_HIP[0] - HIP_TO_FOOT_NOMINAL[0] - 0.04,
            +ORIGIN_TO_HIP[1] + HIP_TO_FOOT_NOMINAL[1] - 0.00,
            +ORIGIN_TO_HIP[2] + HIP_TO_FOOT_NOMINAL[2],
        ),
        "origin_to_hip": (-ORIGIN_TO_HIP[0], +ORIGIN_TO_HIP[1], +ORIGIN_TO_HIP[2]),
        "theta_sign_flips": (1, -1, -1),
        "y_sign_flip": +1,
        "offsets": (-math.pi / 6, +math.pi / 4, -math.radians(57.37)),
    },
    "RL": {
        "motor_ids": (10, 11, 12),
        "limits": (
            (0, math.radians(60)),
            (-math.radians(180), 0),
            (0, math.radians(105)),
        ),
        "gait_offset": 0.5,
        "nominal_pos_body_frame": (
            -ORIGIN_TO_HIP[0] - HIP_TO_FOOT_NOMINAL[0] - 0.04,
            -ORIGIN_TO_HIP[1] - HIP_TO_FOOT_NOMINAL[1] + 0.00,
            +ORIGIN_TO_HIP[2] + HIP_TO_FOOT_NOMINAL[2],
        ),
        "origin_to_hip": (-ORIGIN_TO_HIP[0], -ORIGIN_TO_HIP[1], +ORIGIN_TO_HIP[2]),
        "theta_sign_flips": (-1, 1, 1),
        "y_sign_flip": -1,
        "offsets": (+math.pi / 6, -math.pi / 4, +math.radians(57.37)),
    },
}
