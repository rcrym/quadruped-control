import math
import numpy as np
from robot.constants import L1, L2


class Leg:
    def __init__(
        self,
        name,
        motor_ids,
        limits,
        gait_offset,
        nominal_pos_body_frame,
        origin_to_hip,
        theta_sign_flips,
        y_sign_flip,
        offsets,
    ):
        self.name = name
        self.motor_ids = motor_ids
        self.limits = limits
        self.gait_offset = gait_offset
        self.nominal_pos_body_frame = np.array(nominal_pos_body_frame, dtype=float)
        self.origin_to_hip = np.array(origin_to_hip, dtype=float)
        self.theta_sign_flips = theta_sign_flips
        self.y_sign_flip = y_sign_flip
        self.offsets = offsets

        # Gait state
        self.stance_pos = self.nominal_pos_body_frame.copy()
        self.swing_start = self.nominal_pos_body_frame.copy()

    @classmethod
    def from_config(cls, name, cfg):
        return cls(
            name=name,
            motor_ids=cfg["motor_ids"],
            limits=cfg["limits"],
            gait_offset=cfg["gait_offset"],
            nominal_pos_body_frame=cfg["nominal_pos_body_frame"],
            origin_to_hip=cfg["origin_to_hip"],
            theta_sign_flips=cfg["theta_sign_flips"],
            y_sign_flip=cfg["y_sign_flip"],
            offsets=cfg["offsets"],
        )

    # TODO use the self.y_sign_flip here so that we don't have to flip it before using IK
    # alpha_1 = math.atan(-y / z)
    # or alpha_1 = - math.atan(y / z)
    def inverse_kin(self, x, y, z):
        A = math.sqrt(z**2 + y**2)
        A = max(A, L1 + 1e-6)          # prevent sqrt of negative
        B = math.sqrt(A**2 - L1**2)
        C = math.sqrt(B**2 + x**2)
        C = min(C, 2 * L2 - 1e-6)      # clamp to reachable workspace
        alpha_1 = math.atan(y / z) * self.y_sign_flip

        # alpha_1 = math.atan(y / z) * self.y_sign_flip
        alpha_2 = math.acos(L1 / A)
        alpha_3 = math.atan(x / B)
        alpha_4 = math.acos(C / (2 * L2))
        alpha_5 = math.acos(1 - 0.5 * (C / L2) ** 2)

        s = self.theta_sign_flips
        o = self.offsets

        theta_1 = ((-alpha_1 + alpha_2 - math.pi / 2)) * s[0] + o[0]
        theta_2 = (-(math.pi / 2 + alpha_3 - alpha_4)) * s[1] + o[1]
        theta_3 = ((alpha_5 - math.pi / 2)) * s[2] + o[2]

        return theta_1, theta_2, theta_3
