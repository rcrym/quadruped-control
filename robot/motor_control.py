import asyncio
import time
import moteus
import moteus_pi3hat
from params import CONTROL_LOOP_HZ

LEG_MOTOR_IDS = {
    "FRONT_LEFT": [1, 2, 3],
    "FRONT_RIGHT": [4, 5, 6],
    "BACK_RIGHT": [7, 8, 9],
    "BACK_LEFT": [10, 11, 12],
}


def create_controllers():
    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: LEG_MOTOR_IDS["FRONT_LEFT"],
            2: LEG_MOTOR_IDS["FRONT_RIGHT"],
            3: LEG_MOTOR_IDS["BACK_RIGHT"],
            4: LEG_MOTOR_IDS["BACK_LEFT"],
        }
    )

    query = moteus.QueryResolution()
    query.position = moteus.F32

    controllers = {
        motor_id: moteus.Controller(
            id=motor_id, transport=transport, query_resolution=query
        )
        for motor_id in get_all_motor_ids()
    }

    return controllers, transport


def get_all_motor_ids():
    return [mid for mids in LEG_MOTOR_IDS.values() for mid in mids]


async def async_stop_all_motors(controllers, transport):
    stop_commands = [controllers[mid].make_stop() for mid in get_all_motor_ids()]
    await transport.cycle(stop_commands)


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
        
        print(f"Calibrating motor {controller.id}: velocity={vel:.4f}, torque={torque:.4f}, time={time.time() - start:.2f}s, velocity_threshold={STALL_VELOCITY_THRESHOLD}, torque_threshold={STALL_TORQUE_THRESHOLD}, direction={direction}, motor_id={controller.id}, stall_detected={abs(vel) < STALL_VELOCITY_THRESHOLD and abs(torque) > STALL_TORQUE_THRESHOLD}, vel_ok={abs(vel) < STALL_VELOCITY_THRESHOLD}, torque_ok={abs(torque) > STALL_TORQUE_THRESHOLD}")


        if abs(vel) < STALL_VELOCITY_THRESHOLD and abs(torque) > STALL_TORQUE_THRESHOLD:
            print(f"Motor {controller.id} stalled at hardstop. Setting zero position.")
            break
        
        await asyncio.sleep(dt)

    await controller.set_stop()
    await controller.set_rezero()


DIRECTIONS = {
    "FRONT_LEFT": (1, 1, -1),
    "FRONT_RIGHT": (-1, -1, 1),
    "BACK_RIGHT": (1, -1, 1),
    "BACK_LEFT": (-1, 1, -1),
}


async def calibrate_leg(leg_name, controllers):
    motor_ids = LEG_MOTOR_IDS[leg_name]
    directions = DIRECTIONS[leg_name]

    for motor_id, direction in zip(motor_ids, directions):
        await find_and_set_motor_zero(controllers[motor_id], direction)


async def calibrate_all_legs(controllers):
    for leg_name in LEG_MOTOR_IDS.keys():
    # for leg_name in [list(LEG_MOTOR_IDS.keys())[2]]:  # Calibrate only the first leg
        print(f"Calibrating {leg_name}...")
        await calibrate_leg(leg_name, controllers)
        print(f"{leg_name} calibrated.")
