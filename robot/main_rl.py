import asyncio
import math
import socket
import time
import pygame
import moteus_pi3hat
import numpy as np
from robot.config import (
    ACCEL_LIMIT,
    ATTITUDE_MAX,
    BALANCE_MODE,
    CONTROL_LOOP_HZ,
    CONTROL_LOOP_HZ_RL,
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
import torch
from robot.high_level_control.gait import rot3d, update_gait
from robot.high_level_control.keyboard import keyboard_task
from robot.high_level_control.legs import legs
from robot.high_level_control.utils.math import clamp, radians_to_turns
from robot.low_level_control.create_controllers import create_controllers
from robot.low_level_control.utils.async_stop_all_motors import async_stop_all_motors
from robot.low_level_control.create_transport import create_transport
from robot.low_level_control.imu import (
    apply_imu_rotation_correction,
    apply_imu_rotation_correction_dps_to_rad_s,
    cycle_commands_and_update_IMU,
    get_imu_data,
)
from robot.config import DEBUG_FOOT_POSITIONS
from robot.high_level_control.utils.print_foot_positions import print_foot_positions
import foxglove
from robot.visualization.fox_glove_feet_positions import publish_feet_positions

        # joint_pos={
        #     # Front Left (FL)
        #     "FL_hip_joint": math.radians(-30.0), #RHR
        #     "FL_shoulder_joint": math.radians(-135.0), #RHR
        #     "FL_knee_joint": math.radians(57.37 - 57.37), #RHR # 57.37 actuator angle - 57.37 for sim correction

        #     # Front Right (FR)
        #     "FR_hip_joint": math.radians(30.0), #RHR
        #     "FR_shoulder_joint": math.radians(135.0), #RHR
        #     "FR_knee_joint": math.radians(-57.37 + 57.37), #RHR # 57.37 actuator angle + 57.37 for sim correction

        #     # Rear Right (RR)
        #     "RR_hip_joint": math.radians(-30.0), #RHR
        #     "RR_shoulder_joint": math.radians(135.0), #RHR
        #     "RR_knee_joint": math.radians(-57.37 + 57.37), #RHR # 57.37 actuator angle + 57.37 for sim correction

        #     # Rear Left (RL)
        #     "RL_hip_joint": math.radians(30.0), #RHR
        #     "RL_shoulder_joint": math.radians(-135.0), #RHR
        #     "RL_knee_joint": math.radians(57.37 - 57.37), #RHR # 57.37 actuator angle - 57.37 for sim correction
        # },

RL_LEGS_CONFIG = {
    "FL": {
        "motor_ids": (1, 2, 3),
        "limits": (
            (math.radians(-60), 0), # hip
            (math.radians(-180), 0), # shoulder
            (math.radians(-57.37), math.radians(47.63)), # knee
        ),
        "nominals": (
            (math.radians(-30)),
            (math.radians(-135)),
            (math.radians(57.37 - 57.37)),
        ),
    },
    "FR": {
        "motor_ids": (4, 5, 6),
        "limits": (
            (0, math.radians(60)),
            (0, math.radians(180)),
            (math.radians(-47.63), math.radians(57.37)),
        ),
        "nominals": (
            (math.radians(30)),
            (math.radians(135)),
            (math.radians(-57.37 + 57.37)),
        ),
    },
    "RR": {
        "motor_ids": (7, 8, 9),
        "limits": (
            (math.radians(-60), 0),
            (0, math.radians(180)),
            (math.radians(-47.63), math.radians(57.37)),
        ),
        "nominals": (
            (math.radians(-30)),
            (math.radians(135)),
            (math.radians(-57.37 + 57.37)),
        ),
    },
    "RL": {
        "motor_ids": (10, 11, 12),
        "limits": (
            (0, math.radians(60)),
            (math.radians(-180), 0),
            (math.radians(-57.37), math.radians(47.63)),
        ),
        "nominals": (
            (math.radians(30)),
            (math.radians(-135)),
            (math.radians(57.37 - 57.37)),
        ),
    },
}

async def main():

    transport = create_transport()

    controllers = create_controllers(transport)

    await async_stop_all_motors(controllers, transport)
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_LOOP_HZ_RL

    # start_time = time.time()

    # if DEBUG_FOOT_POSITIONS:
    #     foxglove.start_server(host="0.0.0.0", port=8765)
    #     print("Foxglove running at ws://localhost:8765")

    # Use if you want but recommend manual zeroing. (run ./scripts/easy_zero.py)
    # await calibrate_all_legs(controllers)

    vx = 0.0  # left
    vy = 0.0  # back
    vz = 0.0  # up

    vel_command = np.array([vx, vy, vz])

    omega_x = 0.0  # roll RHR
    omega_y = 0.0  # pitch RHR
    omega_z = 0.0  # yaw RHR

    omega_command = np.array([omega_x, omega_y, omega_z])

    pygame.init()
    pygame.joystick.init()

    game_controller = pygame.joystick.Joystick(0)
    game_controller.init()

    last_imu_result = None  # well save the last one in case a new one doesnt arrive
    

    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.settimeout(0.005)  # 5ms timeout before give up try to receive, half 10ms cycle

    mac_addr = ("192.168.1.x", 5005)

    # last_targets = default_joint_pos.copy()  # safe fallback
    
    next_time = start_time = time.monotonic()

    try:
        while True:
            next_time += dt  # advance target time
            
            pygame.event.pump()
            left_x_axis = game_controller.get_axis(0)  # Left stick X
            left_y_axis = game_controller.get_axis(1)  # Left stick Y
            
            vel_command[0] =  -left_x_axis * LIN_VEL_MAX[1] # NOTE might be flipped dep on controller output
            vel_command[1] = left_y_axis * LIN_VEL_MAX[0] # NOTE might be flipped dep on controller output

            right_x_axis = game_controller.get_axis(3)  # Right stick X
            right_y_axis = game_controller.get_axis(4)  # Right stick Y

            omega_command[2] = -right_x_axis * ROT_VEL_MAX[2] # NOTE might be flipped dep on controller output
            
            
            
            

            
            if last_imu_result is None:
                # if we don't have an imu reading yet because we haven't cycled commands yet
                # NOTE: this ensures for first inference we have imu data. if you interpolate to nominal first it would come frmo the transport though anyway
                print("Waiting for initial IMU reading...")
                while last_imu_result is None:
                    # directly get imu data without cycling commands
                    last_imu_result = await get_imu_data(transport, last_imu_result)
                print("Got initial IMU reading, starting control loop.")
                
            
            
            
            
            
            if last_imu_result is not None:

                att = last_imu_result.attitude

                rate_dps = last_imu_result.rate_dps

                accel_mps2 = last_imu_result.accel_mps2

                euler_rad = last_imu_result.euler_rad

                # attitude = apply_imu_rotation_correction(
                #     euler_rad.roll, euler_rad.pitch, euler_rad.yaw
                # )

                corrected_attitude = apply_imu_rotation_correction(
                    euler_rad.roll, euler_rad.pitch, euler_rad.yaw
                )
                
                correct_rate_rad_s = apply_imu_rotation_correction_dps_to_rad_s(rate_dps.x, rate_dps.y, rate_dps.z)
            

            
            obs = np.concatenate([
                base_lin_vel,        # 3  - from IMU/estimator
                base_ang_vel,        # 3  - from IMU (rad/s, not dps!)
                projected_gravity,   # 3  - from IMU quaternion
                velocity_command,    # 3  - your desired [vx, vy, yaw]
                joint_pos_rel,       # 12 - (current_pos - default_pos)
                joint_vel_rel,       # 12 - current joint velocities
                last_action,         # 12 - previous policy output
            ])

            obs_tensor = torch.tensor(obs, dtype=torch.float32).unsqueeze(0)  # (1, 48)

            client.sendto(obs.tobytes(), mac_addr)
            
            try:
                data, _ = client.recvfrom(1024)
                last_targets = np.frombuffer(data, dtype=np.float32).copy()
            except socket.timeout:
                print("packet dropped, using last targets")
                # last_targets stays the same — hold position
            
            
            
            time_now = time.monotonic()
            t = time_now - start_time  # in seconds
            time.sleep(next_time - time_now)

            # time elapsed since the very start of this script



            

            # trigger = game_controller.get_axis(5)  # Right stick Y
            # print((trigger + 1)/2)
            


            if not BALANCE_MODE:
                
            # vel_command[2] = right_y_axis * LIN_VEL_MAX[2]
            
            # pitch_joystick = -right_y_axis * ATTITUDE_MAX[0]
            # print(right_y_axis, pitch_joystick)
            # print(x_axis, y_axis)

            # compute target foot positions
            feet_target_positions = update_gait(t, vel_command, omega_command)
            foot_to_triangle_centroid = None
            feet_target_positions_with_balancing = None
            # rotate feet_target_positions by the imu around z
            if last_imu_result is not None and BALANCE_MODE:

                att = last_imu_result.attitude

                rate_dps = last_imu_result.rate_dps

                accel_mps2 = last_imu_result.accel_mps2

                euler_rad = last_imu_result.euler_rad

                # attitude = apply_imu_rotation_correction(
                #     euler_rad.roll, euler_rad.pitch, euler_rad.yaw
                # )

                corrected_attitude = apply_imu_rotation_correction(
                    euler_rad.roll, euler_rad.pitch, euler_rad.yaw
                )
                if DEBUG_IMU:
                    print(f"attitude={att.w:.4f},{att.x:.4f},{att.y:.4f},{att.z:.4f}")
                    print(
                        f"rate_dps={rate_dps.x:.3f},{rate_dps.y:.3f},{rate_dps.z:.3f}"
                    )
                    print(
                        f"accel_mps2={accel_mps2.x:.3f},{accel_mps2.y:.3f},{accel_mps2.z:.3f}"
                    )
                    print(
                        f"euler_rad= r={euler_rad.roll:.3f},p={euler_rad.pitch:.3f},y={euler_rad.yaw:.3f}"
                    )
                    print(corrected_attitude)
                    print()

                correct_rate_rad_s = apply_imu_rotation_correction_dps_to_rad_s(rate_dps.x, rate_dps.y, rate_dps.z)
                
                roll_target = math.radians(5.0) * right_x_axis
                pitch_target = math.radians(5.0) * right_y_axis
                # print(roll_target, pitch_target)
                
                roll_error = corrected_attitude[0] - roll_target
                pitch_error = corrected_attitude[1] - pitch_target
                roll_rate = correct_rate_rad_s[0]
                pitch_rate = correct_rate_rad_s[1]

                Kp = 1.0
                Kd = 0.0
                # print(f"pitch_error={pitch_error:.3f} pitch_rate={pitch_rate:.3f}")

                # R = rot3d(-(roll_error * Kp - roll_rate * Kd), -(pitch_error * Kp - pitch_rate * Kd), 0)
                roll_integral += roll_error * dt
                pitch_integral += pitch_error * dt
                roll_integral = clamp(roll_integral, -0.3, 0.3)
                pitch_integral = clamp(pitch_integral, -0.3, 0.3)
                Ki = 2.0
                R = rot3d(
                    -(roll_error * Kp + roll_integral * Ki - roll_rate * Kd),
                    -(pitch_error * Kp + pitch_integral * Ki - pitch_rate * Kd),
                    0
                )
                # print(
                #     -(roll_error * Kp + roll_integral * Ki - roll_rate * Kd),
                #     -(pitch_error * Kp + pitch_integral * Ki - pitch_rate * Kd),
                #     0
                # )
                # actually rotate the feet around X Y zero (ignore z)
                # so they don't rotate around the body origin
                feet_target_positions_as_if_at_body = {
                    name: np.array([pos[0], pos[1], 0.0])
                    for name, pos in feet_target_positions.items()
                }
                

                feet_target_positions_as_if_at_body_rotated = {
                    name: R @ pos
                    for name, pos in feet_target_positions_as_if_at_body.items()
                }
                
                feet_target_positions_with_balancing = {
                    name: np.array([pos[0], pos[1], feet_target_positions[name][2] + pos[2]]) # but back the old z before rotation
                    for name, pos in feet_target_positions_as_if_at_body_rotated.items()
                }

                
                (FL_nom_x, FL_nom_y), (FR_nom_x, FR_nom_y), (RR_nom_x, RR_nom_y) = [feet_target_positions_with_balancing[leg.name][:2] for leg in legs[:3]]
                


                triangle_centroid = np.array([(FL_nom_x + FR_nom_x + RR_nom_x) / 3, (FL_nom_y + FR_nom_y + RR_nom_y) / 3])
                foot_to_triangle_centroid = triangle_centroid * -1

                if DEBUG_FOOT_POSITIONS:
                    # if int(t * 1000) % 5 == 0:
                    # print_foot_positions(feet_target_positions)
                    publish_feet_positions(feet_target_positions_with_balancing)
            # and the foot position after this target (i.e. one dt in the future)
            # this can be used to command the velocity as the actuator passes through the target for less jitter
            feet_target_positions_next = update_gait(t + dt, vel_command, omega_command)

            # commands to be sent to the controllers. we'll do 12 at a time and send in a batch
            controller_commands = []

            # for all four legs (see legs.py)
            for leg in legs:


                if BALANCE_MODE and feet_target_positions_with_balancing:
                    foot_target_position_body_frame = feet_target_positions_with_balancing[
                        leg.name
                    ]  # in body frame
                    if foot_to_triangle_centroid is not None:
                        print(foot_to_triangle_centroid * (trigger + 1)/2)
                        foot_target_position_body_frame[:2] += foot_to_triangle_centroid * (trigger + 1)/2
                        if leg.name == "RL":
                            # foot_target_position_body_frame = leg.nominal_pos_body_frame.copy()
                            foot_target_position_body_frame[2] = foot_target_position_body_frame[2] + 0.10 * (trigger + 1)/2
                else:
                    # get this leg's computed foot target position [x (m), y (m), z (m)]
                    foot_target_position_body_frame = feet_target_positions[
                        leg.name
                    ]  # in body frame
                    
                    foot_target_position_body_frame[2] += 0.05 * right_y_axis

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
                foot_target_position_body_frame_next = feet_target_positions_next[
                    leg.name
                ]
                # foot_target_position_body_frame_next[1] *= leg.y_sign_flip
                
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
                                # velocity=radians_to_turns(target_angle_velocity),
                                velocity=math.nan,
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

            last_imu_result = await cycle_commands_and_update_IMU(
                last_imu_result, controller_commands, transport
            )

            # if BALANCE_MODE:

            #     balance_command = (
            #         -attitude[:2] * IMU_BALANCE_STIFFNESS
            #     ) / dt  # go opposite of attitude

            # # omega_command[0] = balance_command[0]
            # # omega_command[1] = balance_command[1]

            # # this will add the balance but let you still command
            #     omega_command = np.array(
            #         [
            #             omega_x + balance_command[0],
            #             omega_y + balance_command[1],
            #             omega_z,
            #         ]
            #     )

            # print(omega_command)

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
