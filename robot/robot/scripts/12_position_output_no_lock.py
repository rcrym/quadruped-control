import asyncio
import math
import moteus
import moteus_pi3hat
from robot.config import CONTROL_LOOP_HZ
from robot.high_level_control.utils.math import turns_to_deg

async def main():

    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: [1, 2, 3],
            2: [4, 5, 6],
            3: [7, 8, 9],
            4: [10, 11, 12],
        }
    )

    # Create controller objects
    controllers = {
        i: moteus.Controller(id=i, transport=transport)
        for i in range(1, 13)
    }

    print("Monitoring all 12 motors...\n")

    try:
        while True:
            dt = 1.0 / CONTROL_LOOP_HZ

            # Query only — no position/velocity commands to avoid locking motors
            commands = [
                controllers[i].make_query()
                for i in range(3, 4)
            ]

            results = await transport.cycle(commands)

            # Extract positions
            positions = {}
            for i, result in enumerate(results, start=1):
                turns = result.values[moteus.Register.POSITION]
                positions[i] = turns_to_deg(turns)

            # Clear screen (nice live updating view)
            print("\033[H\033[J", end="")

            print("=== QUADRUPED JOINT ANGLES (deg) ===\n")

            print("Front Left   :", f"{positions[1]:7.2f}",)
                # f"{positions[2]:7.2f}",
                # f"{positions[3]:7.2f}")

            # print("Front Right  :", f"{positions[4]:7.2f}",
            #     f"{positions[5]:7.2f}",
            #     f"{positions[6]:7.2f}")

            # print("Rear Right    :", f"{positions[7]:7.2f}",
            #     f"{positions[8]:7.2f}",
            #     f"{positions[9]:7.2f}")

            # print("Rear Left   :", f"{positions[10]:7.2f}",
            #     f"{positions[11]:7.2f}",
            #     f"{positions[12]:7.2f}")

            print("\n(Motor order per leg: Hip, Shoulder, Knee)")

            await asyncio.sleep(dt)
    finally:
        print("Monitoring stopped.")

if __name__ == "__main__":
    asyncio.run(main())