import asyncio
import time
from motor_control import calibrate_all_legs, create_controllers, async_stop_all_motors
from params import CONTROL_LOOP_HZ

async def main():

    controllers, transport = create_controllers()

    await async_stop_all_motors(controllers, transport)
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_LOOP_HZ

    start_time = time.time()
    
    # command = (10, 0, 0) # vx, vy in [mm / s]

    await calibrate_all_legs(controllers)

    try:
        while True:
            t = time.time() - start_time
            
            
            # await asyncio.sleep(dt) # maybe replace with await asyncio.sleep(max(0, dt - computation_time))
    except KeyboardInterrupt:
        # Lowering sequence
        print("\nStopping...")
    finally:
        await transport.cycle([controllers[mid].make_stop() for mid in controllers])
        print("Motors stopped.")

if __name__ == "__main__":
    asyncio.run(main())



    # duration = max(
    #     waypoints[-1][0]
    #     for leg in LEGS.values()
    #     for waypoints in [leg["waypoints"]]
    # )

    # duration = BODY_WAYPOINTS[-1][0]

    # dt = 1.0 / CONTROL_HZ

    # start_time = time.time()
    # print("Running xyz waypoint controller...")

    # body_world_coords = (0, 0, 0)

    # try:
    #     while True:
    #         t = time.time() - start_time

    #         # if t > duration:
    #         #     if LOOP:
    #         #         start_time = time.time()
    #         #         continue
    #         #     else:
    #         #         break

    #         command = (10, 0, 0)  # vx, vy in [mm / s]

    #         # stuff

    #         body_world_coords[0] = body_world_coords[0] + command[0]

    #         # xyz = get_next_body_position(body_world_coords, (command[0], command[1], command[2]))

    #         # body_world_coords = (xyz[0], xyz[1], xyz[2])

    #         for leg_name, leg in LEGS.items():
    #             x, y, z, vx, vy, vz = interpolate_xyz(t, leg["waypoints"])
    #             # xyz = transform_to_leg_frame(leg_name, *xyz) # flips the y axis on right side
    #             angles_0 = inverse_kin(leg_name, x, y, z)
    #             angles_1 = inverse_kin(leg_name, x + vx * dt, y + vy * dt, z + vz * dt)

    #             angle_velocities = tuple(
    #                 (a1 - a0) / dt for a0, a1 in zip(angles_0, angles_1)
    #             )

    #             for motor_id, angle_rad, angle_velocity, (lo, hi) in zip(
    #                 leg["motor_ids"], angles_0, angle_velocities, leg["limits"]
    #             ):
    #                 angle_rad = clamp(angle_rad, lo, hi)
    #                 # print(motor_id)
    #                 # print(radians_to_turns(angle_rad))

    #                 #                     1
    #                 # -0.08333333333333333
    #                 # 2
    #                 # -0.25
    #                 # 3
    #                 # 0.15919444444444447
    #                 commands.append(
    #                     controllers[motor_id].make_position(
    #                         position=radians_to_turns(angle_rad),
    #                         velocity=radians_to_turns(angle_velocity),
    #                         accel_limit=ACCEL_LIMIT,
    #                         velocity_limit=VEL_LIMIT,
    #                         maximum_torque=MAX_TORQUE,
    #                         watchdog_timeout=0.5,
    #                     )
    #                 )

    #         await transport.cycle(commands)
    #         await asyncio.sleep(dt)

    # except KeyboardInterrupt:
    #     print("\nStopping...")
    # finally:
    #     await transport.cycle([controllers[mid].make_stop() for mid in controllers])
    #     print("Motors stopped.")



