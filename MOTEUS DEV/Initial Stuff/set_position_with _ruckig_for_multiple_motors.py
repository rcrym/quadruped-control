import asyncio
import moteus
import csv
import time
import os

# Configuration
MOTOR_IDS = [1, 2, 3]  # CAN IDs
TARGET_POSITIONS = [-1.0, 0.5, 1.2]  # Example positions for each motor
VELOCITY_LIMIT = 1.0
MAX_TORQUE = 2.0
DURATION_LIMIT = 0.5  # seconds
LOOP_INTERVAL = 0.02  # ~50Hz

async def main():
    transport = moteus.get_singleton_transport()

    # Create controller objects for each motor
    controllers = [moteus.Controller(id=i, transport=transport) for i in MOTOR_IDS]

    # Stop all motors at start (clear faults)
    await transport.cycle([c.make_stop() for c in controllers])
    await asyncio.sleep(0.1)

    data_log = []
    start_time = time.time()

    # CSV setup
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'multi_motor_log.csv')

    print(f"Logging for {DURATION_LIMIT} seconds...")

    try:
        while True:
            timestamp = time.time() - start_time
            if timestamp >= DURATION_LIMIT:
                print(f"Time limit of {DURATION_LIMIT}s reached. Stopping...")
                break

            # Create position commands for all motors
            commands = []
            for c, target_pos in zip(controllers, TARGET_POSITIONS):
                commands.append(
                    c.make_position(
                        position=target_pos,
                        velocity=VELOCITY_LIMIT,
                        maximum_torque=MAX_TORQUE,
                        query=True
                    )
                )

            # Send commands and get results
            results = await transport.cycle(commands)

            if results:
                for idx, result in enumerate(results):
                    actual_pos = result.values[moteus.Register.POSITION]
                    actual_vel = result.values[moteus.Register.VELOCITY]
                    # Cmd_Accel is 0.0 since no Ruckig used
                    data_log.append([
                        timestamp,
                        MOTOR_IDS[idx],
                        TARGET_POSITIONS[idx],
                        actual_pos,
                        VELOCITY_LIMIT,
                        actual_vel,
                        0.0
                    ])

            await asyncio.sleep(LOOP_INTERVAL)

    finally:
        # Save CSV
        if data_log:
            with open(csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    'Time', 'Motor_ID', 'Target_Pos', 'Actual_Pos', 'Target_Vel', 'Actual_Vel', 'Cmd_Accel'
                ])
                writer.writerows(data_log)
            print(f"Success: {len(data_log)} rows saved to {csv_path}")

        # Stop all motors
        await transport.cycle([c.make_stop() for c in controllers])

if __name__ == "__main__":
    asyncio.run(main())
