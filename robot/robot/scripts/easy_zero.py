import asyncio
import sys
import termios
import tty
import moteus
import moteus_pi3hat
from robot.low_level_control.create_controllers import create_controllers
from robot.low_level_control.utils.get_all_motor_ids import get_all_motor_ids
from robot.low_level_control.create_transport import create_transport


def wait_for_keypress(prompt):
    print(prompt, flush=True)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


async def rezero_motors(controllers, motor_ids):
    """Stop then rezero a set of motors."""
    for mid in motor_ids:
        await controllers[mid].set_stop()
    for mid in motor_ids:
        await controllers[mid].set_rezero()
    print(f"  Zeroed motors: {motor_ids}")


async def main():
    transport = create_transport()
    
    controllers = create_controllers(transport)

    groups = [
        ("Motors 1–6  (FL + FR legs)", [1, 2, 3, 4, 5, 6]),
        ("Motors 7–12 (BR + BL legs)", [7, 8, 9, 10, 11, 12]),
    ]

    print("=== Manual Zero Calibration ===")
    print("Hold each set of legs at their zero position, then press any key.\n")

    try:
        for label, motor_ids in groups:
            wait_for_keypress(f"[{label}]  Hold at zero and press any key...")
            await rezero_motors(controllers, motor_ids)
            print(f"  Done.\n")

        print("All motors zeroed. Stopping.")

    finally:
        stop_commands = [controllers[mid].make_stop() for mid in get_all_motor_ids()]
        await transport.cycle(stop_commands)


if __name__ == "__main__":
    asyncio.run(main())
