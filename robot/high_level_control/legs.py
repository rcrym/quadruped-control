from robot.config import LEGS_CONFIG
from robot.high_level_control.leg import Leg

legs = [Leg.from_config(name, cfg) for name, cfg in LEGS_CONFIG.items()]