import moteus_pi3hat
from robot.config import LEGS_CONFIG


def create_transport() -> moteus_pi3hat.Pi3HatRouter:
    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: list(LEGS_CONFIG["FL"]["motor_ids"]),
            2: list(LEGS_CONFIG["FR"]["motor_ids"]),
            3: list(LEGS_CONFIG["RR"]["motor_ids"]),
            4: list(LEGS_CONFIG["RL"]["motor_ids"]),
        }
    )

    return transport
