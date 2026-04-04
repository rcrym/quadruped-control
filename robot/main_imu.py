import asyncio
import math
import time
import pygame
import moteus_pi3hat
import numpy as np
from robot.config import (
    ACCEL_LIMIT,
    ATTITUDE_MAX,
    BALANCE_MODE,
    CONTROL_LOOP_HZ,
    DEBUG_IMU,
    IMU_BALANCE_STIFFNESS,
    IMU_READ_IN_CYCLE,
    KEYBOARD_MODE,
    LIN_VEL_MAX,
    MAX_TORQUE,
    PEE_MODE,
    ROT_VEL_MAX,
    SIMULATED_MODE,
    VEL_LIMIT,
    WATCHDOG_TIMEOUT,
)

from robot.high_level_control.gait import rot3d, update_gait
from robot.high_level_control.keyboard import keyboard_task
from robot.high_level_control.legs import legs
from robot.high_level_control.utils.math import clamp, radians_to_turns
from robot.low_level_control.create_controllers import create_controllers
from robot.low_level_control.utils.async_stop_all_motors import async_stop_all_motors
from robot.low_level_control.create_transport import create_transport
from robot.low_level_control.imu import (
    apply_imu_rotation_correction,
    apply_imu_rotation_correction_accel_mps2,
    apply_imu_rotation_correction_dps_to_rad_s,
    # cycle_commands_and_update_IMU,
    get_imu_data,
)
from robot.config import DEBUG_FOOT_POSITIONS
from robot.high_level_control.utils.print_foot_positions import print_foot_positions
import foxglove
from robot.visualization.fox_glove_feet_positions import publish_feet_positions
from scipy.signal import butter, lfilter_zi, lfilter


async def main():

    transport = create_transport()

    controllers = create_controllers(transport)

    await async_stop_all_motors(controllers, transport)
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_LOOP_HZ

    start_time = time.time()

    if DEBUG_FOOT_POSITIONS:
        foxglove.start_server(host="0.0.0.0", port=8765)
        print("Foxglove running at ws://localhost:8765")

    # Use if you want but recommend manual zeroing. (run ./scripts/easy_zero.py)
    # await calibrate_all_legs(controllers)

    vx = 0.0  # forwards
    vy = 0.0  # right
    vz = 0.0  # up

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

    # pygame.init()
    # pygame.joystick.init()

    # game_controller = pygame.joystick.Joystick(0)
    # game_controller.init()

    # last_imu_result = None  # well save the last one in case a new one doesnt arrive
    # roll_integral = 0.0
    # pitch_integral = 0.0
    
    last_imu_result = None
    
    last_print_time = 0.0
    
    
    body_velocity = np.array([0.0, 0.0, 0.0])

    # Before loop — design a 2nd-order lowpass at e.g. 5Hz cutoff
    def make_butter_lowpass(cutoff_hz, fs_hz, order=2):
        nyq = fs_hz / 2.0
        b, a = butter(order, cutoff_hz / nyq, btype='low')
        return b, a

    b, a = make_butter_lowpass(cutoff_hz=5.0, fs_hz=CONTROL_LOOP_HZ)

    # Initialize per-axis filter state (3 axes)
    zi_x = lfilter_zi(b, a) * 0.0
    zi_y = lfilter_zi(b, a) * 0.0
    zi_z = lfilter_zi(b, a) * 0.0

    try:
        while True:
            # BALANCE_MODE = game_controller.get_button(0)
            # record timestamp of computation start
            computation_time_start = time.time()

            # time elapsed since the very start of this script
            t = time.time() - start_time  # in seconds

            
            last_imu_result = await get_imu_data(transport, last_imu_result)


            if last_imu_result is not None and time.time() - last_print_time >= 0.01:

                att = last_imu_result.attitude

                rate_dps = last_imu_result.rate_dps

                accel_mps2 = last_imu_result.accel_mps2

                euler_rad = last_imu_result.euler_rad
                
                print(last_imu_result.attitude.w)
                
                
                
                
                print("reported imu euler angles (rad):", euler_rad.roll, euler_rad.pitch, euler_rad.yaw)
                print("reported imu euler angles (deg):", math.degrees(euler_rad.roll), math.degrees(euler_rad.pitch), math.degrees(euler_rad.yaw))
                corrected_attitude = apply_imu_rotation_correction(euler_rad.roll, euler_rad.pitch, euler_rad.yaw)
                
                corrected_omega = apply_imu_rotation_correction_dps_to_rad_s(rate_dps.x, rate_dps.y, rate_dps.z)
                
                corrected_accel = apply_imu_rotation_correction_accel_mps2(accel_mps2.x, accel_mps2.y, accel_mps2.z)
                
                
                # omega_body = np.array([x, y, z])
                
                imu_offset_body = np.array([53.25000 / 1000, 58.60000 / 1000, 0.0])  # in meters, in body frame after mounting correction
                
                centripetal = np.cross(corrected_omega, np.cross(corrected_omega, imu_offset_body))
                

                accel_corrected = corrected_accel - centripetal
                print("corrected rads/s rounded:", round(corrected_omega[0], 2), round(corrected_omega[1], 2), round(corrected_omega[2], 2))
                print("corrected acceleration rounded (m/s^2):", round(accel_corrected[0], 2), round(accel_corrected[2], 2), round(accel_corrected[1], 2))   # multiplied by 1000 to convert to mm/s^2 for easier understanding
                print("uncorrected acceleration rounded (m/s^2):", round(accel_mps2.x, 2), round(accel_mps2.y, 2), round(accel_mps2.z, 2))
                # print corrected attitude in degrees for easier understanding
                print("corrected imu euler angles (deg):", math.degrees(corrected_attitude[0]), math.degrees(corrected_attitude[1]), math.degrees(corrected_attitude[2]))
                
                print("corrected imu euler angles (rad):", corrected_attitude)  
                last_print_time = time.time()
                body_velocity += np.array([accel_mps2.x, accel_mps2.y, accel_mps2.z]) * dt  # Update body velocity
                print("estimated body velocity (m/s):", round(body_velocity[0], 2), round(body_velocity[1], 2), round(body_velocity[2], 2))
                
                body_velocity += np.array([accel_mps2.x, accel_mps2.y, accel_mps2.z]) * dt

                vx_f, zi_x = lfilter(b, a, [body_velocity[0]], zi=zi_x)
                vy_f, zi_y = lfilter(b, a, [body_velocity[1]], zi=zi_y)
                vz_f, zi_z = lfilter(b, a, [body_velocity[2]], zi=zi_z)

                body_velocity_filtered = np.array([vx_f[0], vy_f[0], vz_f[0]])
                print("filtered body velocity (m/s):", round(body_velocity_filtered[0], 2), round(body_velocity_filtered[1], 2), round(body_velocity_filtered[2], 2))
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
