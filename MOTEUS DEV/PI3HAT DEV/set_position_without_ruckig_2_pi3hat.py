import asyncio
import moteus
import moteus_pi3hat
import csv
import time
import os
import math

async def main():

    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
    1: [1, 2, 3],
                       },  # Map servo IDs to Pi3Hat buses
    )
    
    c1 = moteus.Controller(id=1, transport=transport)
    c2 = moteus.Controller(id=2, transport=transport)
    c3 = moteus.Controller(id=3, transport=transport)

    # Clear faults
    await transport.cycle([
        c1.make_stop(),
        c3.make_stop(),
    ])
    await asyncio.sleep(0.1)

    data_log = []
    start_time = time.time()
    
    duration_limit = 10.0
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'motor_log.csv')

    print(f"Logging for {duration_limit} seconds...")

    try:
        while True:
            timestamp = time.time() - start_time

            if timestamp >= duration_limit:
                print("⏹ Time limit reached")
                break

            try:
                results = await asyncio.wait_for(
                    transport.cycle([
                        c1.make_position(
                            position=math.nan,
                            velocity=20.1,
                            maximum_torque=0.2,
                            # watchdog_timeout=0.5,
                            query=True
                        ),
                        c2.make_position(
                            position=math.nan,
                            velocity=20.1,
                            maximum_torque=0.2,
                            # watchdog_timeout=0.5,
                          
                            query=True
                        ),
                        c3.make_position(
                            position=math.nan,
                            velocity=20.1,
                            maximum_torque=0.2,
                            # watchdog_timeout=0.5,
                          
                            query=True
                        ),
                    ]),
                    timeout=0.1
                )
            except asyncio.TimeoutError:
                print("❌ transport.cycle TIMED OUT — servo not responding")
                break

            if results:
                for i, r in enumerate(results):
                    mode = r.values[moteus.Register.MODE]
                    fault = r.values[moteus.Register.FAULT]
                    pos = r.values[moteus.Register.POSITION]
                    vel = r.values[moteus.Register.VELOCITY]

                    print(f"Motor {i+1}: mode={mode} fault={fault} pos={pos:.3f} vel={vel:.3f}")

                # data_log.append([
                #     timestamp,
                #     results[0].values[moteus.Register.POSITION],
                #     results[0].values[moteus.Register.VELOCITY],
                #     results[1].values[moteus.Register.POSITION],
                #     results[1].values[moteus.Register.VELOCITY],
                # ])

            await asyncio.sleep(0.01)  # ~200Hz

    finally:
        print("Stopping motors...")

        await transport.cycle([
            c1.make_stop(),
            c2.make_stop(),
            c3.make_stop(),
        ])

        if data_log:
            with open(csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    "time",
                    "motor1_pos",
                    "motor1_vel",
                    "motor2_pos",
                    "motor2_vel"
                ])
                writer.writerows(data_log)

            print(f"Saved {len(data_log)} rows to {csv_path}")

if __name__ == "__main__":
    asyncio.run(main())
