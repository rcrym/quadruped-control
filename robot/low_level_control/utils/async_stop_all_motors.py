from robot.low_level_control.utils.get_all_motor_ids import get_all_motor_ids

async def async_stop_all_motors(controllers, transport):
    stop_commands = [controllers[mid].make_stop() for mid in get_all_motor_ids()]
    await transport.cycle(stop_commands)