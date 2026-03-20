from robot.config import LEGS_CONFIG

def get_all_motor_ids():
    return [mid for leg in LEGS_CONFIG.values() for mid in leg["motor_ids"]]