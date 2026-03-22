import asyncio
import moteus
import moteus_pi3hat
import csv
import time
import os
import math

async def main():
    
    # qr = moteus.QueryResolution()
    # qr.q_current = moteus.mp.F32
    # qr.d_current = moteus.mp.F32

    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
    # 1: [1, 2, 3],
    1: [1, 2, 3]
                       },  # Map servo IDs to Pi3Hat buses
    )
    
    # c1 = moteus.Controller(id=1, transport=transport, query_resolution=qr)
    # c2 = moteus.Controller(id=2, transport=transport, query_resolution=qr)
    # c3 = moteus.Controller(id=3, transport=transport, query_resolution=qr)

    c1 = moteus.Controller(id=1, transport=transport)
    c2 = moteus.Controller(id=2, transport=transport)
    c3 = moteus.Controller(id=3, transport=transport)

    # Clear faults
    await transport.cycle([
        c1.make_stop(),
        c2.make_stop(),
        c3.make_stop(),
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
            
            acceleration_limit = 100.0
            maximum_torque = 1000.0
            
            t = timestamp
            
            
            knee_start = 5.48 * (8 / 360)  # in turns
            shoulder_start = 27.18 * (8 / 360)  # in turns
            hip_start = 1.65 * (8 / 360)  # in turns
            
            
            knee_middle = -84.67 * (8 / 360)  # in turns
            shoulder_middle = 65.07 * (8 / 360)  # in turns
            hip_middle = -15.74 * (8 / 360)  # in turns
            
            knee_end = 8.72 * (8 / 360)  # in turns
            shoulder_end = 11.11 * (8 / 360)  # in turns
            hip_end = -41.16 * (8 / 360)  # in turns
            
            
            
            time_start = 2.0
            time_middle = 2.5
            time_end = 3.0
            
            
            # if t < time_start:
            #     knee_pos = knee_start
            #     shoulder_pos = shoulder_start
            #     hip_pos = hip_start
            # elif time_start <= t <= time_middle:
            #     knee_pos = knee_start + max(0.0, min((t-time_start) / (time_middle-time_start), 1.0)) * (knee_end - knee_start) # start + percentage from start to end but clamped between 0 and 1 then * the distance from start to end
            #     shoulder_pos = shoulder_start + max(0.0, min((t-time_start) / (time_middle-time_start), 1.0)) * (shoulder_end - shoulder_start)
            #     hip_pos = hip_start + max(0.0, min((t-time_start) / (time_middle-time_start), 1.0)) * (hip_end - hip_start)            
            
            # elif time_middle <= t <= time_end:
            #     knee_pos = knee_end + max(0.0, min((t-time_middle) / (time_end-time_middle), 1.0)) * (knee_start - knee_end) # start + percentage from start to end but clamped between 0 and 1 then * the distance from start to end
            #     shoulder_pos = shoulder_end + max(0.0, min((t-time_middle) / (time_end-time_middle), 1.0)) * (shoulder_start - shoulder_end)
            #     hip_pos = hip_end + max(0.0, min((t-time_middle) / (time_end-time_middle), 1.0)) * (hip_start - hip_end)            
            
            # else: # t > time_extend_end:
            #     knee_pos = knee_end + max(0.0, min((t-time_middle) / ((time_end)-time_middle), 1.0)) * (knee_start  - knee_end) # t end is 700 timesteps after 6 seconds. Flip ends and starts to go back
            #     shoulder_pos = shoulder_end + max(0.0, min((t-time_middle) / ((time_end)-time_middle), 1.0)) * (shoulder_start - shoulder_end) 
            #     hip_pos = hip_end + max(0.0, min((t-time_middle) / ((time_end)-time_middle), 1.0)) * (hip_start - hip_end)
                
                
            def lerp(a, b, s):
                return a + max(0.0, min(s, 1.0)) * (b - a)

            if t < time_start:
                knee_pos = knee_start
                shoulder_pos = shoulder_start
                hip_pos = hip_start

            elif time_start <= t <= time_middle:
                s = (t - time_start) / (time_middle - time_start)

                knee_pos = lerp(knee_start, knee_middle, s)
                shoulder_pos = lerp(shoulder_start, shoulder_middle, s)
                hip_pos = lerp(hip_start, hip_middle, s)

            elif time_middle <= t <= time_end:
                s = (t - time_middle) / (time_end - time_middle)

                knee_pos = lerp(knee_middle, knee_end, s)
                shoulder_pos = lerp(shoulder_middle, shoulder_end, s)
                hip_pos = lerp(hip_middle, hip_end, s)

            else:
                knee_pos = knee_end
                shoulder_pos = shoulder_end
                hip_pos = hip_end

                # interpolate between these:
                # # beginning crouch: Knee Position: 5.48 deg, Shoulder Position: 27.18 deg, Hip Position: 1.65 deg
                # jump extension: Knee Position: -84.67 deg, Shoulder Position: 65.07 deg, Hip Position: -15.74 deg
                # side crouch/landing: Knee Position: 8.72 deg, Shoulder Position: 11.11 deg, Hip Position: -41.16 deg

                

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
                        c3.make_position(
                            position=hip_pos,
                            accel_limit=acceleration_limit,
                            velocity=math.nan,
                            velocity_limit=20.0,
                            maximum_torque=maximum_torque,
                            watchdog_timeout=0.5,
                            query=True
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

                    # print(f"Motor {i+1}: mode={mode} fault={fault} pos={pos:.3f} vel={vel:.3f} d_current={d_current:.3f} q_current={q_current:.3f}")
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
