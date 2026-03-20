import moteus
import moteus_pi3hat
from config import LEGS_CONFIG
from robot.low_level_control.utils.get_all_motor_ids import get_all_motor_ids


def create_controllers():
    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: list(LEGS_CONFIG["FL"]["motor_ids"]),
            2: list(LEGS_CONFIG["FR"]["motor_ids"]),
            3: list(LEGS_CONFIG["RR"]["motor_ids"]),
            4: list(LEGS_CONFIG["RL"]["motor_ids"]),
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

