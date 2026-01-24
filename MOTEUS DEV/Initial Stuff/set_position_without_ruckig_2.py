import asyncio
import moteus
import csv
import time
import os

async def main():
    transport = moteus.get_singleton_transport()
    c = moteus.Controller(id=1, transport=transport)

    # 1. Clear faults and initialize
    await transport.cycle([c.make_stop()])
    await asyncio.sleep(0.1)

    data_log = []
    start_time = time.time()
    
    # Configuration
    duration_limit = 0.5  # Stop exactly after 0.5 seconds
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'motor_log_without_ruckig.csv')

    print(f"Logging for {duration_limit} seconds...")

    try:
        while True:
            timestamp = time.time() - start_time
            
            # Check if time is up
            if timestamp >= duration_limit:
                print(f"Time limit of {duration_limit}s reached. Stopping...")
                break

            target_pos = -1
            target_vel_limit = 1

            results = await transport.cycle([
                c.make_position(
                    position=target_pos,
                    velocity=target_vel_limit,
                    maximum_torque=2.0,
                    query=True
                )
            ])

            if results:
                actual_pos = results[0].values[moteus.Register.POSITION]
                actual_vel = results[0].values[moteus.Register.VELOCITY]
                
                # Append data including the 0.0 for Cmd_Accel (since no Ruckig)
                data_log.append([
                    timestamp, target_pos, actual_pos, target_vel_limit, actual_vel, 0.0
                ])

            # Loop at roughly 50Hz (0.02s)
            await asyncio.sleep(0.02)

    finally:
        # Save logic (runs after loop break)
        if data_log:
            with open(csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['Time', 'Target_Pos', 'Actual_Pos', 'Target_Vel', 'Actual_Vel', 'Cmd_Accel'])
                writer.writerows(data_log)
            print(f"Success: {len(data_log)} rows saved to {csv_path}")
        
        # Safely release the motor
        await transport.cycle([c.make_stop()])

if __name__ == "__main__":
    asyncio.run(main())