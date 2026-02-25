# import asyncio
# import math
# import time

# import moteus
# import moteus_pi3hat

# # ---------------- GLOBAL SETTINGS ----------------

# GEAR_RATIO = 8.0
# CONTROL_HZ = 200
# LOOP = True

# ACCEL_LIMIT = 100.0
# VEL_LIMIT = 100.0
# MAX_TORQUE = 0.2

# # ---------------- PER-MOTOR CONFIG ----------------
# # Format:
# # motor_id: {
# #     "waypoints": [(time_sec, angle_deg), ...],
# #     "limits": (min_deg, max_deg)
# # }
# MOTOR_START = 1
# NUM_MOTORS = 3

# MOTORS = {
  
  
# #   Front Left   :   Hip: 0 to 60. Shoulder 0 to 180. Knee 0 to -105


# # Rear Right: Hip 0 to 60. Shoulder 0 to -180. Knee 0 to 105

# # Rear Left: Hip: 0 to -60. Shoulder 0 to 180. Knee 0 to -105

#     # FRONT LEFT
#     1: {"waypoints": [(0, 0), (2, 60), (4, 0)], "limits": (0, 60)},
#     2: {"waypoints": [(0, 0), (2, 180), (4, 0)], "limits": (0, 180)},
#     3: {"waypoints": [(0, 0), (2, -105), (4, 0)], "limits": (-105, 0)},

#     # # FRONT RIGHT
#     # 4: {"waypoints": [(0, 0), (2, -30), (4, 0)], "limits": (-90, 90)},
#     # 5: {"waypoints": [(0, 10), (2, 40), (4, 10)], "limits": (-60, 70)},
#     # 6: {"waypoints": [(0, 15), (2, -55), (4, 15)], "limits": (-90, 20)},

#     # # REAR RIGHT
#     # 7: {"waypoints": [(0, 0), (2, 60), (4, 0)], "limits": (0, 60)},
#     # 8: {"waypoints": [(0, 0), (2, -180), (4, 0)], "limits": (-180, 0)},
#     # 9: {"waypoints": [(0, 0), (2, 105), (4, 0)], "limits": (0, 105)},

#     # # REAR LEFT
#     # 10: {"waypoints": [(0, 0), (2, -60), (4, 0)], "limits": (-60, 0)},
#     # 11: {"waypoints": [(0, 0), (2, 180), (4, 0)], "limits": (0, 180)},
#     # 12: {"waypoints": [(0, 0), (2, -105), (4, 0)], "limits": (-105, 0)},
# }

# # -------------------------------------------------


# def clamp(value, lo, hi):
#     return max(lo, min(value, hi))


# def degrees_to_turns(deg):
#     return deg * (GEAR_RATIO / 360.0)


# def interpolate(t, waypoints):
#     if t <= waypoints[0][0]:
#         return waypoints[0][1]

#     for i in range(len(waypoints) - 1):
#         t0, a0 = waypoints[i]
#         t1, a1 = waypoints[i + 1]

#         if t0 <= t <= t1:
#             alpha = (t - t0) / (t1 - t0)
#             return a0 + alpha * (a1 - a0)

#     return waypoints[-1][1]


# async def main():

#     transport = moteus_pi3hat.Pi3HatRouter(
#         servo_bus_map={
#             1: [1, 2, 3],
#             2: [4, 5, 6],
#             3: [7, 8, 9],
#             4: [10, 11, 12],
#         }
#     )

#     # query = moteus.QueryResolution()
#     # query.position = moteus.F32

#     controllers = {
#         i: moteus.Controller(
#             id=i,
#             transport=transport,
#             # query_resolution=query,
#         )
#         for i in range(MOTOR_START, NUM_MOTORS+1)
#     }

#     # Clear faults
#     await transport.cycle(
#         [controllers[i].make_stop() for i in range(MOTOR_START, NUM_MOTORS+1)]
#     )
#     await asyncio.sleep(0.1)

#     dt = 1.0 / CONTROL_HZ

#     duration = max(
#         max(wp[0] for wp in MOTORS[i]["waypoints"])
#         for i in MOTORS
#     )

#     start_time = time.time()

#     print("Running explicit 12-motor waypoint controller...")

#     try:
#         while True:

#             t = time.time() - start_time

#             if t > duration:
#                 if LOOP:
#                     start_time = time.time()
#                     continue
#                 else:
#                     break

#             commands = []

#             for motor_id in MOTORS:

#                 cfg = MOTORS[motor_id]
#                 waypoints = cfg["waypoints"]
#                 lo, hi = cfg["limits"]

#                 angle_deg = interpolate(t, waypoints)

#                 # HARD LIMIT CLAMP
#                 angle_deg = clamp(angle_deg, lo, hi)

#                 position_turns = degrees_to_turns(angle_deg)

#                 commands.append(
#                     controllers[motor_id].make_position(
#                         position=position_turns,
#                         velocity=math.nan,
#                         accel_limit=ACCEL_LIMIT,
#                         velocity_limit=VEL_LIMIT,
#                         maximum_torque=MAX_TORQUE,
#                         watchdog_timeout=0.5,
#                     )
#                 )

#             await transport.cycle(commands)

#             await asyncio.sleep(dt)

#     except KeyboardInterrupt:
#         print("\nStopping...")

#     finally:
#         await transport.cycle(
#             [controllers[i].make_stop() for i in range(MOTOR_START, NUM_MOTORS+1)]
#         )
#         print("All motors stopped.")


# if __name__ == "__main__":
#     asyncio.run(main())















import asyncio
import math
import time

import moteus
import moteus_pi3hat


# ---------------- GLOBAL SETTINGS ----------------

GEAR_RATIO = 8.0
CONTROL_HZ = 200
LOOP = True

ACCEL_LIMIT = 50.0
VEL_LIMIT = 50.0
MAX_TORQUE = 0.2


# ---------------- PER-MOTOR CONFIG ----------------
# Format:
# motor_id: {
#     "waypoints": [(time_sec, angle_deg), ...],
#     "limits": (min_deg, max_deg)
# }



# MOTORS = {

#     # FRONT LEFT
#     1: {"waypoints": [(0, 0), (2, 60), (4, 0)], "limits": (0, 60)},
#     2: {"waypoints": [(0, 0), (2, 180), (4, 0)], "limits": (0, 180)},
#     3: {"waypoints": [(0, 0), (2, -105), (4, 0)], "limits": (-105, 0)},

#     # FRONT RIGHT
#     4: {"waypoints": [(0, 0), (2, -60), (4, 0)], "limits": (-60, 0)},
#     5: {"waypoints": [(0, 10), (2, 180), (4, 10)], "limits": (0, 180)},
#     6: {"waypoints": [(0, 15), (2, 105), (4, 15)], "limits": (0, 105)},


#     # REAR RIGHT
#     7: {"waypoints": [(0, 0), (2, 60), (4, 0)], "limits": (0, 60)},
#     8: {"waypoints": [(0, 0), (2, -180), (4, 0)], "limits": (-180, 0)},
#     9: {"waypoints": [(0, 0), (2, 105), (4, 0)], "limits": (0, 105)},

#     # REAR LEFT
#     10: {"waypoints": [(0, 0), (2, -60), (4, 0)], "limits": (-60, 0)},
#     11: {"waypoints": [(0, 0), (2, 180), (4, 0)], "limits": (0, 180)},
#     12: {"waypoints": [(0, 0), (2, -105), (4, 0)], "limits": (-105, 0)},
# }

# SPEED = 0.5

# MOTORS = {

#     # FRONT LEFT
#     1: {"waypoints": [(0,30), (0.1*SPEED, 30), (0.2, 30)], "limits": (0, 60)},
#     2: {"waypoints": [(0,80), (0.1*SPEED, 90), (0.2*SPEED, 80)], "limits": (0, 180)},
#     3: {"waypoints": [(0,-42.5), (0.1*SPEED, -52.5), (0.2*SPEED, -42.5)], "limits": (-105, 0)},

#     # FRONT RIGHT
#     4: {"waypoints": [(0,-30), (0.1*SPEED, -30), (0.2*SPEED, -30)], "limits": (-60, 0)},
#     5: {"waypoints": [(0, 90), (0.1*SPEED, 80), (0.2*SPEED, 90)], "limits": (0, 180)},
#     6: {"waypoints": [(0, 52.5), (0.1*SPEED, 42.5), (0.2*SPEED, 52.5)], "limits": (0, 105)},


#     # REAR RIGHT
#     7: {"waypoints": [(0,30), (0.1*SPEED, 30), (0.2*SPEED, 30)], "limits": (0, 60)},
#     8: {"waypoints": [(0,-80), (0.1*SPEED, -90), (0.2*SPEED, -80)], "limits": (-180, 0)},
#     9: {"waypoints": [(0,42.5), (0.1*SPEED, 52.5), (0.2*SPEED, 42.5)], "limits": (0, 105)},

#     # REAR LEFT
#     10: {"waypoints": [(0,-30), (0.1*SPEED, -30), (0.2*SPEED, -30)], "limits": (-60, 0)},
#     11: {"waypoints": [(0,90), (0.1*SPEED, 80), (0.2*SPEED, 90)], "limits": (0, 180)},
#     12: {"waypoints": [(0,-52.5), (0.1*SPEED, -42.5), (0.2*SPEED, -52.5)], "limits": (-105, 0)},
# }


L1 = 79.5   #mm
L2 = 120    #mm
L3 = 120    #mm

# y_0 = L1      #mm
# x_0 = 0       #mm
# z_0 = 200     #mm


x_0 = 0       #mm
y_0 = L1      #mm
z_0 = 240 / math.sqrt(2)     #mm

def inverse_kin(x, y, z):
    
    A = math.sqrt(z**2 + y**2)
    

    
    B = math.sqrt(A**2 - L1**2)
    
    C = math.sqrt(B**2 + x**2)
    

    
    alpha_1 = math.atan(y / z)
    
    alpha_2 = math.acos(L1 / A)
    
    alpha_3 = math.atan(x / B)
    
    alpha_4 = math.acos(C / (2 * L2))
    
    alpha_5 = math.acos(1 - (1/2) * (( C / L2)**2))
    
    theta_1 = alpha_1 + alpha_2 - (math.pi / 2)
    
    theta_2 = -((math.pi / 2) + alpha_3 - alpha_4)
    
    theta_3 = alpha_5 - (math.pi / 2)
    
    print("before offset")
    print(theta_1, theta_2, theta_3)

    
    theta_1 = theta_1 - (math.pi / 6)
    
    theta_2 = theta_2 - (math.pi / 4)
    
    theta_3 = theta_3 + (57.31 * (math.pi / 180))
    print("after offset")
    print(theta_1, theta_2, theta_3)
    
    # print(A, B, C, alpha_1, alpha_2, alpha_3, alpha_4, alpha_5)
    # print("alpha")
    # print(alpha_1 + alpha_2)
    return theta_1, theta_2, theta_3
    
    
    
    

# STANDING:

theta_1, theta_2, theta_3 = inverse_kin(x_0, y_0, z_0)



print(theta_1 * (180 / math.pi), theta_2 * (180 / math.pi), theta_3 * (180 / math.pi))

MOTORS = {

    # FRONT LEFT
    1: {"waypoints": [(0, theta_1)], "limits": (-60 * (math.pi / 180), 0)},
    2: {"waypoints": [(0, theta_2)], "limits": (-180 * (math.pi / 180), 0)},
    3: {"waypoints": [(0, theta_3)], "limits": (0, 105* (math.pi / 180))},

    # # FRONT RIGHT
    # 4: {"waypoints": [(0,-30)], "limits": (-60, 0)},
    # 5: {"waypoints": [(0, 90)], "limits": (0, 180)},
    # 6: {"waypoints": [(0, 52.5)], "limits": (0, 105)},


    # # REAR RIGHT
    # 7: {"waypoints": [(0,30)], "limits": (0, 60)},
    # 8: {"waypoints": [(0,-90)], "limits": (-180, 0)},
    # 9: {"waypoints": [(0,52.5)], "limits": (0, 105)},

    # # REAR LEFT
    # 10: {"waypoints": [(0,-30)], "limits": (-60, 0)},
    # 11: {"waypoints": [(0,90)], "limits": (0, 180)},
    # 12: {"waypoints": [(0,-52.5)], "limits": (-105, 0)},
}

# -------------------------------------------------


def clamp(value, lo, hi):
    lo, hi = min(lo, hi), max(lo, hi)
    return max(lo, min(value, hi))


def radians_to_turns(radians):
    return radians * (GEAR_RATIO / (2 * math.pi))

def degrees_to_turns(deg):
    return deg * (GEAR_RATIO / 360.0)


def interpolate(t, waypoints):
    if t <= waypoints[0][0]:
        return waypoints[0][1]

    for i in range(len(waypoints) - 1):
        t0, a0 = waypoints[i]
        t1, a1 = waypoints[i + 1]

        if t0 <= t <= t1:
            alpha = (t - t0) / (t1 - t0)
            return a0 + alpha * (a1 - a0)

    return waypoints[-1][1]


async def main():

    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: [1, 2, 3],
            2: [4, 5, 6],
            3: [7, 8, 9],
            4: [10, 11, 12],
        }
    )

    query = moteus.QueryResolution()
    query.position = moteus.F32

    # ✅ Only create controllers for motors defined in MOTORS
    controllers = {
        motor_id: moteus.Controller(
            id=motor_id,
            transport=transport,
            query_resolution=query,
        )
        for motor_id in MOTORS.keys()
    }

    # Clear faults ONLY for active motors
    await transport.cycle(
        [controllers[motor_id].make_stop() for motor_id in controllers]
    )
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_HZ

    duration = max(
        max(wp[0] for wp in MOTORS[motor_id]["waypoints"])
        for motor_id in MOTORS
    )

    start_time = time.time()

    print("Running multi-motor waypoint controller...")

    try:
        while True:

            t = time.time() - start_time

            if t > duration:
                if LOOP:
                    start_time = time.time()
                    continue
                else:
                    break

            commands = []

            for motor_id in MOTORS:

                cfg = MOTORS[motor_id]
                waypoints = cfg["waypoints"]
                lo, hi = cfg["limits"]

                # angle_deg = interpolate(t, waypoints)
                
                angle_rad = waypoints[0][1]
                # Hard limit clamp

                
                angle_rad = clamp(angle_rad, lo, hi)

                # position_turns = degrees_to_turns(angle_deg)
                
                position_turns = radians_to_turns(angle_rad)

                print(motor_id)
                print(position_turns)
#                 1
# -0.6666666666666666
# 2
# -2.0
# 3
# 1.2735555555555558
                
                commands.append(
                    controllers[motor_id].make_position(
                        position=position_turns,
                        velocity=math.nan,
                        accel_limit=ACCEL_LIMIT,
                        velocity_limit=VEL_LIMIT,
                        maximum_torque=MAX_TORQUE,
                        watchdog_timeout=0.5,
                    )
                )

            await transport.cycle(commands)
            await asyncio.sleep(dt)

    except KeyboardInterrupt:
        print("\nStopping...")

    finally:
        await transport.cycle(
            [controllers[motor_id].make_stop() for motor_id in controllers]
        )
        print("Active motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())