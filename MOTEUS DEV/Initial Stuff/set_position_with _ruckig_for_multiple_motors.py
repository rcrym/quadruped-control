import asyncio
import moteus
import time

# Configuration
MOTOR_IDS = [1, 2, 3]                 # CAN IDs
TARGET_POSITIONS = [-1.0, 0.5, 1.2]   # Target positions per motor
VELOCITY_LIMIT = 1.0
MAX_TORQUE = 2.0
DURATION_LIMIT = 0.5                 # seconds
LOOP_INTERVAL = 0.02                 # ~50 Hz

async def main():
    transport = moteus.get_singleton_transport()

    # Create controllers
    controllers = [
        moteus.Controller(id=i, transport=transport)
        for i in MOTOR_IDS
    ]

    # Clear faults / stop all motors
    await transport.cycle([c.make_stop() for c in controllers])
    await asyncio.sleep(0.1)

    start_time = time.time()
    print(f"Running motors for {DURATION_LIMIT} seconds...")

    try:
        while True:
            if time.time() - start_time >= DURATION_LIMIT:
                break

            commands = [
                c.make_position(
                    position=pos,
                    velocity=VELOCITY_LIMIT,
                    maximum_torque=MAX_TORQUE,
                )
                for c, pos in zip(controllers, TARGET_POSITIONS)
            ]

            await transport.cycle(commands)
            await asyncio.sleep(LOOP_INTERVAL)

    finally:
        # Safely stop all motors
        await transport.cycle([c.make_stop() for c in controllers])
        print("Motors stopped.")

if __name__ == "__main__":
    asyncio.run(main())
