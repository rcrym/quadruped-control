import asyncio
import math
import moteus
import moteus_pi3hat

GEAR_RATIO = 8.0
UPDATE_RATE = 0.05  # 20 Hz


def turns_to_deg(turns):
    return turns * (360.0 / GEAR_RATIO)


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

            # Build query commands
            commands = [
                controllers[i].make_position(
                    position=math.nan,
                    velocity=math.nan,
                    query=True
                )
                for i in range(1, 13)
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

            print("Front Left   :", f"{positions[1]:7.2f}",
                f"{positions[2]:7.2f}",
                f"{positions[3]:7.2f}")

            print("Front Right  :", f"{positions[4]:7.2f}",
                f"{positions[5]:7.2f}",
                f"{positions[6]:7.2f}")

            print("Rear Right    :", f"{positions[7]:7.2f}",
                f"{positions[8]:7.2f}",
                f"{positions[9]:7.2f}")

            print("Rear Left   :", f"{positions[10]:7.2f}",
                f"{positions[11]:7.2f}",
                f"{positions[12]:7.2f}")

            print("\n(Motor order per leg: Hip, Shoulder, Knee)")

            await asyncio.sleep(UPDATE_RATE)
    finally:
        await transport.cycle(
            [controllers[motor_id].make_stop() for motor_id in controllers]
        )
        print("Active motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())