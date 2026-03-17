import math
from constants import LEG_HOME

# Flips the theta angles for each leg if needed
THETA_SIGN_FLIPS = {
    "FRONT_LEFT": (1, 1, 1),
    "BACK_LEFT": (-1, 1, 1),
    "FRONT_RIGHT": (-1, -1, -1),
    "BACK_RIGHT": (1, -1, -1),
}

# Used to convert from actuator zero to kinematic zero for each leg
OFFSETS = {
    "FRONT_LEFT": (-math.pi / 6, -math.pi / 4, +math.radians(57.31)),
    "BACK_LEFT": (+math.pi / 6, -math.pi / 4, +math.radians(57.31)),
    "FRONT_RIGHT": (+math.pi / 6, +math.pi / 4, -math.radians(57.31)),
    "BACK_RIGHT": (-math.pi / 6, +math.pi / 4, -math.radians(57.31)),
}


# L2 = L3 = 120.0 mm for our robot
def inverse_kin(
    leg_name: str, L1: float, L2: float, L3: float, x: float, y: float, z: float
) -> tuple[float, float, float]:
    """Return (theta1, theta2, theta3) in radians for foot position (x, y, z)."""
    A = math.sqrt(z**2 + y**2)
    B = math.sqrt(A**2 - L1**2)
    C = math.sqrt(B**2 + x**2)

    alpha_1 = math.atan(y / z)
    alpha_2 = math.acos(L1 / A)
    alpha_3 = math.atan(x / B)
    alpha_4 = math.acos(C / (2 * L2))
    alpha_5 = math.acos(1 - 0.5 * (C / L2) ** 2)

    theta_1 = ((-alpha_1 + alpha_2 - math.pi / 2)) * THETA_SIGN_FLIPS[leg_name][0] + OFFSETS[
        leg_name
    ][0]
    theta_2 = (-(math.pi / 2 + alpha_3 - alpha_4)) * THETA_SIGN_FLIPS[leg_name][1] + OFFSETS[
        leg_name
    ][1]
    theta_3 = ((alpha_5 - math.pi / 2)) * THETA_SIGN_FLIPS[leg_name][2] + OFFSETS[leg_name][
        2
    ]

    return theta_1, theta_2, theta_3


# Because our y directions are flipped, use this to convert from body frame to leg frame before calling inverse_kin


Y_SIGN = {
    "FRONT_LEFT": 1,
    "FRONT_RIGHT": -1,
    "BACK_LEFT": 1,
    "BACK_RIGHT": -1,
}


def body_to_leg_frame(leg_name, bx, by, bz):
    return LEG_HOME[0] + bx, LEG_HOME[1] + Y_SIGN[leg_name] * by, LEG_HOME[2] + bz
