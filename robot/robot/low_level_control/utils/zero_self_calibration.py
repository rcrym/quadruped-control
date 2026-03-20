import asyncio
import time

import moteus

from robot.config import CONTROL_LOOP_HZ, LEGS_CONFIG


async def find_and_set_motor_zero(controller, direction):

    start = time.time()

    CALIBRATION_VELOCITY = 0.5  # [turns/s] low velocity for calibration
    CALIBRATION_MAX_TORQUE = 0.5
    CALIBRATION_TIMEOUT = 20.0  # [s] max time to spend on calibration per motor

    # To detect when it reaches hardstop
    STALL_TORQUE_THRESHOLD = 0.05
    STALL_VELOCITY_THRESHOLD = 0.08

    dt = 1.0 / CONTROL_LOOP_HZ

    while True:

        if time.time() - start > CALIBRATION_TIMEOUT:
            raise RuntimeError("Calibration timeout")

        result = await controller.set_position(
            velocity=direction * CALIBRATION_VELOCITY,
            velocity_limit=CALIBRATION_VELOCITY,
            maximum_torque=CALIBRATION_MAX_TORQUE,
            query=True,
        )

        vel = result.values[moteus.Register.VELOCITY]
        torque = result.values[moteus.Register.TORQUE]

        print(
            f"Calibrating motor {controller.id}: velocity={vel:.4f}, torque={torque:.4f}, time={time.time() - start:.2f}s, velocity_threshold={STALL_VELOCITY_THRESHOLD}, torque_threshold={STALL_TORQUE_THRESHOLD}, direction={direction}, motor_id={controller.id}, stall_detected={abs(vel) < STALL_VELOCITY_THRESHOLD and abs(torque) > STALL_TORQUE_THRESHOLD}, vel_ok={abs(vel) < STALL_VELOCITY_THRESHOLD}, torque_ok={abs(torque) > STALL_TORQUE_THRESHOLD}"
        )

        if abs(vel) < STALL_VELOCITY_THRESHOLD and abs(torque) > STALL_TORQUE_THRESHOLD:
            print(f"Motor {controller.id} stalled at hardstop. Setting zero position.")
            break

        await asyncio.sleep(dt)

    await controller.set_stop()
    await controller.set_rezero()


# DIRECTIONS = {
#     "FRONT_LEFT": (1, 1, -1),
#     "FRONT_RIGHT": (-1, -1, 1),
#     "BACK_RIGHT": (1, -1, 1),
#     "BACK_LEFT": (-1, 1, -1),
# }


def get_calibration_direction(limits):
    """
    Derive calibration direction from joint limits.
    The hardstop that defines zero is whichever bound == 0.
    If upper bound is 0 (limit is (-X, 0)): move positive (+1) toward it.
    If lower bound is 0 (limit is (0, +X)): move negative (-1) toward it.
    """
    directions = []
    for lo, hi in limits:
        if hi == 0:
            directions.append(1)
        else:
            directions.append(-1)
    return tuple(directions)


async def calibrate_leg(leg_name, controllers):
    leg = LEGS_CONFIG[leg_name]
    motor_ids = leg["motor_ids"]
    directions = get_calibration_direction(leg["limits"])

    for motor_id, direction in zip(motor_ids, directions):
        await find_and_set_motor_zero(controllers[motor_id], direction)


async def calibrate_all_legs(controllers):
    for leg_name in LEGS_CONFIG:
        print(f"Calibrating {leg_name}...")
        await calibrate_leg(leg_name, controllers)
        print(f"{leg_name} calibrated.")
