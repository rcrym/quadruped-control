import asyncio
import time

import moteus_pi3hat
import numpy as np
from robot.config import (
    ACCEL_LIMIT,
    CONTROL_LOOP_HZ,
    IMU_BALANCE_STIFFNESS,
    IMU_READ_IN_CYCLE,
    KEYBOARD_MODE,
    MAX_TORQUE,
    SIMULATED_MODE,
    VEL_LIMIT,
    WATCHDOG_TIMEOUT,
)

from robot.high_level_control.gait import update_gait
from robot.high_level_control.keyboard import keyboard_task
from robot.high_level_control.legs import legs
from robot.high_level_control.utils.math import clamp, radians_to_turns
from robot.low_level_control.create_controllers import create_controllers
from robot.low_level_control.utils.async_stop_all_motors import async_stop_all_motors
from robot.low_level_control.create_transport import create_transport
from robot.low_level_control.imu import apply_imu_rotation_correction

async def main():

    transport = create_transport()

    controllers = create_controllers(transport)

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

    omega_x = 0.0  # roll
    omega_y = 0.0  # pitch
    omega_z = 0.0  # yaw

    omega_command = np.array([omega_x, omega_y, omega_z])

    if KEYBOARD_MODE:
        print(
            "WASD: move  |  QE: yaw  |  SPACE/SHIFT: up and down  |  Any other key: stop  |  X: quit"
        )

        asyncio.create_task(keyboard_task(vel_command, omega_command))

    
    last_imu_result = None # well save the last one in case a new one doesnt arrive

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
                foot_target_position_body_frame = foot_target_position[
                    leg.name
                ]  # in body frame

                # subtract the vector to get to the hip so now the foot position is relative to the hip. i.e. what inverse kin wants
                foot_target_position_leg_frame = (
                    foot_target_position_body_frame - leg.origin_to_hip
                )

                # convert cartesian [x (m), y (m), z (m)] relative to hip to angles [theta_1 / hip (rad), theta_2 / shoulder (rad), theta_3 / knee (rad)]
                target_angles = np.array(
                    leg.inverse_kin(*foot_target_position_leg_frame)
                )  # * unpacks list [x (m), y (m), z (m)] into arguments
                # calling it on leg.inverse_kin lets us know which leg is using it so that we

                # repeat, calculate the angles in the future
                foot_target_position_body_frame_next = foot_target_position_next[
                    leg.name
                ]
                foot_target_position_leg_frame_next = (
                    foot_target_position_body_frame_next - leg.origin_to_hip
                )
                target_angles_next = np.array(
                    leg.inverse_kin(*foot_target_position_leg_frame_next)
                )

                # compute angular velocity
                target_ang_velocities = (target_angles_next - target_angles) / dt

                # zips motor_ids, target angles, target ang velocities, and leg limits
                for motor_id, target_angle, target_angle_velocity, (lo, hi) in zip(
                    leg.motor_ids, target_angles, target_ang_velocities, leg.limits
                ):

                    # clamp to prevent ever going past hardstops
                    target_angle_rad_clamped = clamp(target_angle, lo, hi)

                    # add to commands list
                    if not SIMULATED_MODE:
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
            # we're going to get the imu data in the same cycle
            # transport.cycle()    Arguments:
            # request_attitude: This is present to allow producing IMU
            # data in the same SPI cycle as CAN data with an mjbots
            # pi3hat.
            # result = await transport.cycle(controller_commands, request_attitude=True)
            # attitude = moteus_pi3hat.Attitude()  # create a container



            if IMU_READ_IN_CYCLE:
                # When request_attitude=True, the attitude is returned as a
                # response from a "special" servo with ID -1 and the type
                # moteus_pi3hat.CanAttitudeWrapper.
                result = await transport.cycle(controller_commands, request_attitude=True)
                # imu_result = [
                #     x for x in result
                #     if x.id == -1 and isinstance(x, moteus_pi3hat.CanAttitudeWrapper)][0]
                
                # this version uses () so that it's a generator then we will take the first that meets the condition with next() with the default being None
                # instead of creating whole new list of everything that meets condition and could be empty which would mean the [0] is out of bounds and causes a crash
                imu_result = next(
                (x for x in result if x.id == -1 and isinstance(x, moteus_pi3hat.CanAttitudeWrapper)),
                None,
            )
            else:
                
                imu_result = await transport.attitude()

            if imu_result is not None:
                # we got something this time
                # update the last_imu
                last_imu_result = imu_result
            
            if last_imu_result is not None:
                # have we ever got anything
                # we'll use the last_imu everytime because it was either the last time we got something
                # or it was just now we got something
                
                att = last_imu_result.attitude
                print(f"attitude={att.w:.4f},{att.x:.4f},{att.y:.4f},{att.z:.4f}")

                rate_dps = last_imu_result.rate_dps
                print(f"rate_dps={rate_dps.x:.3f},{rate_dps.y:.3f},{rate_dps.z:.3f}")

                accel_mps2 = last_imu_result.accel_mps2
                print(f"accel_mps2={accel_mps2.x:.3f},{accel_mps2.y:.3f},{accel_mps2.z:.3f}")

                euler_rad = last_imu_result.euler_rad
                print(f"euler_rad= r={euler_rad.roll:.3f},p={euler_rad.pitch:.3f},y={euler_rad.yaw:.3f}")


                attitude = apply_imu_rotation_correction(euler_rad.roll, euler_rad.pitch, euler_rad.yaw)
                print(apply_imu_rotation_correction(euler_rad.roll, euler_rad.pitch, euler_rad.yaw))
                print()
                
                balance_command = (-attitude[:2] * IMU_BALANCE_STIFFNESS) / dt # go opposite of attitude
            
                omega_command[0] = balance_command[0]
                omega_command[1] = balance_command[1]
                
                print(omega_command)
            
            computation_time_end = time.time()
            computation_time = computation_time_end - computation_time_start
            await asyncio.sleep(
                max(0, dt - computation_time)
            )  # Example: if we're going at 100Hz and computation took 2ms we only need to sleep for 8ms

    except KeyboardInterrupt:
        # TODO Add that lowering sequence from other script
        print("\nStopping...")
    finally:
        await transport.cycle([controllers[mid].make_stop() for mid in controllers])
        print("Motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())
