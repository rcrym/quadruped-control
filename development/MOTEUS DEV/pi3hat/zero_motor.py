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
    # 1: [1, 2, 3],
    1: [1, 2]
                       },  # Map servo IDs to Pi3Hat buses
    )
    
    c1 = moteus.Controller(id=1, transport=transport)
    c2 = moteus.Controller(id=2, transport=transport)
    # c3 = moteus.Controller(id=3, transport=transport)

    # Clear faults
    await transport.cycle([
        c1.make_stop(),
        c2.make_stop(),
        # c3.make_stop(),
    ])
    await asyncio.sleep(0.1)

    data_log = []
    start_time = time.time()
    
    duration_limit = 120.0
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'motor_log.csv')

    print(f"Logging for {duration_limit} seconds...")


    timestep = 0.01
    try:
        while True:
            timestamp = time.time() - start_time
            
            position = 15.0 * (8/ 360)  # Convert degrees to turns

            if timestamp >= duration_limit:
                print("⏹ Time limit reached")
                break

            # position is a sin wave:
            wave = 2.0 * math.sin(timestamp * 3 * math.pi)
            
            
            speed = 1.0
            
            # pos1 = ((15 - (-80)) * math.sin(timestamp * speed * math.pi) + -80) * (8 / 360)  # Convert degrees to turn
            
            pos1 = ((2.35 - 0.1) * math.cos(timestamp * speed * math.pi))  + 0.1 # in turns

            position = wave * position  # 15 degrees in turns
            
            # position from - 1.5 to -0.34 turns:
            pos2_min = -1.5
            pos2_max = -0.34
            pos2 = ((pos2_min - pos2_max) * math.sin(timestamp * speed
                        * math.pi) + pos2_min)  # in turns
            
            
                
            # pos2 = 0.5 - ((1.0 - 0.0) * math.sin(timestamp * speed * math.pi)) # in turns
            
            acceleration_limit = 600.0
            maximum_torque = 1000.0
            
            t = timestamp
            knee_start = 9.06 * (8 / 360)  # in turns
            shoulder_start = 4.94 * (8 / 360)  # in turns
            # hip_start = 0.0
            
            knee_end = -74.81 * (8 / 360)  # in turns
            shoulder_end = 68.96 * (8 / 360)  # in turns
            # hip_end = 0.0
            
            
            time_extend_start = 2.0
            time_extend_end = 2.1
            time_crouch_end = 3.5
            
            
            if t < time_extend_start:
                knee_pos = knee_start
                shoulder_pos = shoulder_start
                # hip_pos = hip_start
            elif time_extend_start <= t <= time_extend_end:
                knee_pos = knee_start + max(0.0, min((t-time_extend_start) / (time_extend_end-time_extend_start), 1.0)) * (knee_end - knee_start) # start + percentage from start to end but clamped between 0 and 1 then * the distance from start to end
                shoulder_pos = shoulder_start + max(0.0, min((t-time_extend_start) / (time_extend_end-time_extend_start), 1.0)) * (shoulder_end - shoulder_start)
                # hip_pos = hip_start + max(0.0, min((t-time_extend_start) / (time_extend_end-time_extend_start), 1.0)) * (hip_end - hip_start)            
            else: # t > time_extend_end:
                knee_pos = knee_end + max(0.0, min((t-time_extend_end) / ((time_crouch_end)-time_extend_end), 1.0)) * (knee_start  - knee_end) # t end is 700 timesteps after 6 seconds. Flip ends and starts to go back
                shoulder_pos = shoulder_end + max(0.0, min((t-time_extend_end) / ((time_crouch_end)-time_extend_end), 1.0)) * (shoulder_start - shoulder_end) 
                # hip_pos = hip_end + max(0.0, min((t-time_extend_end) / ((time_crouch_end)-time_extend_end), 1.0)) * (hip_start - hip_end)

            try:
                results = await asyncio.wait_for(
                    transport.cycle([
                        c1.make_position(
                            position=knee_pos,
                            accel_limit=acceleration_limit,
                            velocity=math.nan,
                            velocity_limit=20.0,
                            maximum_torque=maximum_torque,
                            watchdog_timeout=0.5,
                            query=True
                        ),
                        c2.make_position(
                            
                            position=shoulder_pos,
                            accel_limit=acceleration_limit,
                            velocity=math.nan,
                            velocity_limit=20.0,
                            maximum_torque=maximum_torque,
                            watchdog_timeout=0.5,
                            query=True
                            # position=1,
                            # velocity=0,
                            # velocity_limit=0.5,
                        ),
                        # c3.make_position(
                        #     position=math.nan,
                        #     velocity=20.1,
                        #     maximum_torque=0.2,
                        #     # watchdog_timeout=0.5,
                          
                        #     query=True
                        # ),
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
                    # d_current = r.values[moteus.Register.D_CURRENT]
                    # q_current = r.values[moteus.Register.Q_CURRENT]

                    print(f"Motor {i+1}: mode={mode} fault={fault} pos={pos:.3f} vel={vel:.3f}")

                # data_log.append([
                #     timestamp,
                #     results[0].values[moteus.Register.POSITION],
                #     results[0].values[moteus.Register.VELOCITY],
                #     results[1].values[moteus.Register.POSITION],
                #     results[1].values[moteus.Register.VELOCITY],
                # ])

            await asyncio.sleep(timestep)  # ~200Hz

    finally:
        print("Stopping motors...")

        await transport.cycle([
            c1.make_stop(),
            c2.make_stop(),
            # c3.make_stop(),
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
