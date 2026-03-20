import asyncio
import time

import numpy as np
from config import (ACCEL_LIMIT, CONTROL_LOOP_HZ, KEYBOARD_MODE, MAX_TORQUE,
                    VEL_LIMIT, WATCHDOG_TIMEOUT)

from robot.high_level_control.gait import update_gait
from robot.high_level_control.keyboard import keyboard_task
from robot.high_level_control.legs import legs
from robot.high_level_control.utils.math import clamp, radians_to_turns
from robot.low_level_control.motor_controllers import create_controllers
from robot.low_level_control.utils.async_stop_all_motors import \
    async_stop_all_motors


async def main():

    controllers, transport = create_controllers()

    await async_stop_all_motors(controllers, transport)
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_LOOP_HZ

    start_time = time.time()

    # Use if you want but recommend manual zeroing. (run ./scripts/easy_zero.py)
    # await calibrate_all_legs(controllers)
    

    vx = 0.0
    vy = 0.0
    vz = 0.0
    
    vel_command = np.array([vx, vy, vz])
    
    omega_x = 0.0 # roll
    omega_y = 0.0 # pitch
    omega_z = 0.0 # yaw


    omega_command = np.array([omega_x, omega_y, omega_z])


    if KEYBOARD_MODE:
        print("WASD: move  |  QE: yaw  |  SPACE/SHIFT: up and down  |  Any other key: stop  |  X: quit")

        asyncio.create_task(keyboard_task(vel_command, omega_command))
    
    
    
    try:
        while True:
            # record timestamp of computation start
            computation_time_start = time.time()
            
            # time elapsed since the very start of this script
            t = time.time() - start_time
            
            # compute target foot positions
            foot_target_position = update_gait(t, vel_command, omega_command)
            # and the foot position after this target (i.e. one dt in the future)
            # this can be used to command the velocity as the actuator passes through the target for less jitter
            foot_target_position_next = update_gait(t + dt, vel_command, omega_command)
            
            # commands to be sent to the controllers. we'll do 12 at a time and send in a batch
            controller_commands = []

            # for all four legs (see legs.py)
            for leg in legs:
                
                # get this leg's computed foot target position [x (m), y (m), z (m)]
                foot_target_position_body_frame = foot_target_position[leg.name] # in body frame
                
                # subtract the vector to get to the hip so now the foot position is relative to the hip. i.e. what inverse kin wants
                foot_target_position_leg_frame  = foot_target_position_body_frame - leg.origin_to_hip
                
                # convert cartesian [x (m), y (m), z (m)] relative to hip to angles [theta_1 / hip (rad), theta_2 / shoulder (rad), theta_3 / knee (rad)]
                target_angles = np.array(leg.inverse_kin(*foot_target_position_leg_frame)) # * unpacks list [x (m), y (m), z (m)] into arguments
                # calling it on leg.inverse_kin lets us know which leg is using it so that we 
                
                # repeat, calculate the angles in the future
                foot_target_position_body_frame_next = foot_target_position_next[leg.name]
                foot_target_position_leg_frame_next = foot_target_position_body_frame_next - leg.origin_to_hip
                target_angles_next = np.array(leg.inverse_kin(*foot_target_position_leg_frame_next))
                
                # compute angular velocity
                target_ang_velocities = (target_angles_next - target_angles) / dt
                
                # zips motor_ids, target angles, target ang velocities, and leg limits
                for motor_id, target_angle, target_angle_velocity, (lo, hi) in zip(
                    leg.motor_ids, target_angles, target_ang_velocities, leg.limits
                ):
                    
                    # clamp to prevent ever going past hardstops
                    target_angle_rad_clamped = clamp(target_angle, lo, hi)

                    # add to commands list
                    controller_commands.append(
                        controllers[motor_id].make_position(
                            position=radians_to_turns(target_angle_rad_clamped),
                            velocity=radians_to_turns(target_angle_velocity),
                            accel_limit=ACCEL_LIMIT,
                            velocity_limit=VEL_LIMIT,
                            maximum_torque=MAX_TORQUE,
                            watchdog_timeout=WATCHDOG_TIMEOUT,
                        )
                    )

            # send all 12 commands
            await transport.cycle(controller_commands)
            
            computation_time_end = time.time()
            computation_time = computation_time_end - computation_time_start
            await asyncio.sleep(max(0, dt - computation_time)) # Example: if we're going at 100Hz and computation took 2ms we only need to sleep for 8ms
    
    except KeyboardInterrupt:
        # TODO Add that lowering sequence from other script
        print("\nStopping...")
    finally:
        await transport.cycle([controllers[mid].make_stop() for mid in controllers])
        print("Motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())