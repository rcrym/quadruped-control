import asyncio
import moteus
import csv
import time
from ruckig import InputParameter, OutputParameter, Ruckig, Result

async def main():
    transport = moteus.get_singleton_transport()
    c = moteus.Controller(id=1, transport=transport)
    
    # 1. Initialize and Query Start Position
    stop_results = await transport.cycle([c.make_stop(query=True)])
    if not stop_results:
        print("Failed to connect to motor.")
        return

    current_actual_pos = stop_results[0].values[moteus.Register.POSITION]
    
    # 2. Setup Ruckig
    otg = Ruckig(1, 0.002) 
    inp = InputParameter(1)
    out = OutputParameter(1)

    inp.max_velocity = [10.0]
    inp.max_acceleration = [20.0]
    inp.max_jerk = [100.0]

    inp.current_position = [current_actual_pos]
    inp.target_position = [-1.0] 

    # 3. Data Storage for CSV
    data_log = []
    start_time = time.time()

    print(f"Moving from {current_actual_pos:.3f} to 1.0 and logging data...")

    while True:
        res = otg.update(inp, out)
        
        results = await transport.cycle([
            c.make_position(
                position=out.new_position[0],
                velocity=out.new_velocity[0],
                maximum_torque=10.0,
                query=True
            )
        ])

        if results:
            timestamp = time.time() - start_time
            actual_pos = results[0].values[moteus.Register.POSITION]
            actual_vel = results[0].values[moteus.Register.VELOCITY]
            
            # --- ACCESS FAULT FIELD ---
            fault_code = results[0].values[moteus.Register.FAULT]
            
            cmd_accel = out.new_acceleration[0]
            
            # Store data in a list (added Fault to the log as well)
            data_log.append([
                timestamp, 
                out.new_position[0], actual_pos, 
                out.new_velocity[0], actual_vel, 
                cmd_accel, fault_code
            ])

            # Print status and fault code to the terminal
            print(f"Target: {out.new_position[0]:7.3f} | Actual: {actual_pos:7.3f} | Fault: {int(fault_code)}", end='\r')

            # Emergency stop if a hardware fault occurs
            if fault_code != 0:
                print(f"\nHardware Fault Detected! Code: {int(fault_code)}")
                break

        out.pass_to_input(inp)

        if res == Result.Finished:
            print(f"\nTarget Reached. Saving CSV...")
            break

        await asyncio.sleep(0.002)

    # 4. Write to CSV File
    with open('motor_log.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['Time', 'Target_Pos', 'Actual_Pos', 'Target_Vel', 'Actual_Vel', 'Cmd_Accel', 'Fault'])
        writer.writerows(data_log)
    
    print("File saved as 'motor_log.csv'")
    await transport.cycle([c.make_stop()])

if __name__ == "__main__":
    asyncio.run(main())