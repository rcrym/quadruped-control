import asyncio
import math
import time

import moteus
import moteus_pi3hat

# ─────────────────────────────────────────────
# Hardware constants
# ─────────────────────────────────────────────
GEAR_RATIO      = 8.0
CONTROL_HZ      = 200
ACCEL_LIMIT     = 10.0
VEL_LIMIT       = 50.0
MAX_TORQUE      = 5
LOOP            = True

# Link lengths (mm)
L1 = 79.5
L2 = 120.0
L3 = 120.0

# ─────────────────────────────────────────────
# Default standing position
# ─────────────────────────────────────────────
HOME = (
    0.0,                            # x (mm)
    L1,                             # y (mm)
    # 240.0 / math.sqrt(2),   # z (mm)
    -240.0 / math.sqrt(2),   # z (mm)
)

HOME_FLIPS = {
  "FRONT_LEFT": 1,
  "BACK_LEFT": 1,
  "FRONT_RIGHT": -1,
  "BACK_RIGHT": -1,
}


# "BACK_LEFT": 
#   (
#     math.pi / 6,
#     -math.pi / 4,
#     +math.radians(57.31),
# ),
# "FRONT_RIGHT": 
#   (
#     -math.pi / 6,
#     +math.pi / 4,
#     -math.radians(57.31),
# ),
# "BACK_RIGHT": 
#   (
#     +math.pi / 6,
#     +math.pi / 4,
#     -math.radians(57.31),
# ),
# }

# HOMES ={
  
#   "FRONT_LEFT": (
#     0.0,                            # x (mm)
#     L1,                             # y (mm)
#     # 240.0 / math.sqrt(2),   # z (mm)
#     -180.0 / math.sqrt(2),   # z (mm)
# ),
  
#   "BACK_LEFT": (
#     0.0,                            # x (mm)
#     L1,                             # y (mm)
#     # 240.0 / math.sqrt(2),   # z (mm)
#     -180.0 / math.sqrt(2),   # z (mm)
# ),
# }


def offsetFromHome(leg_name, x, y, z):
  return HOME[0] + x, HOME[1] + HOME_FLIPS[leg_name] * y, HOME[2] + z

# ─────────────────────────────────────────────
# Inverse kinematics
# ─────────────────────────────────────────────
# Joint-angle offsets (radians) that map IK output → motor zero convention
OFFSETS = {
  "FRONT_LEFT": 
  (
    -math.pi / 6,             # good
    -math.pi / 4,             # good
    +math.radians(57.31),     # good
),
"BACK_LEFT": 
  (
    +math.pi / 6,             # good
    -math.pi / 4,             # good
    +math.radians(57.31),     # good
),
"FRONT_RIGHT": 
  (
    +math.pi / 6,
    +math.pi / 4,
    -math.radians(57.31),
),
"BACK_RIGHT": 
  (
    -math.pi / 6,
    +math.pi / 4,
    -math.radians(57.31),
),
}


THETA_FLIPS = {
  "FRONT_LEFT": 
  (
    1,
    1,
    1,
),
"BACK_LEFT": 
  (
    -1,
    1,
    1,
),
"FRONT_RIGHT": 
  (
    -1,
    -1,
    -1,
),
"BACK_RIGHT": 
  (
    1,
    -1,
    -1,
),
}


ALPHA_FLIPS = {
  "FRONT_LEFT": 1,    # good
  "BACK_LEFT": 1,     # good
  "FRONT_RIGHT": 1,
  "BACK_RIGHT": 1,
}

def inverse_kin(leg_name: str, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Return (theta1, theta2, theta3) in radians for foot position (x, y, z)."""

    A = math.sqrt(z**2 + y**2)
    B = math.sqrt(A**2 - L1**2)
    C = math.sqrt(B**2 + x**2)

    alpha_1 = math.atan(y / z ) * ALPHA_FLIPS[leg_name] 
    alpha_2 = math.acos(L1 / A)
    alpha_3 = math.atan(x/ B)
    alpha_4 = math.acos(C / (2 * L2))
    alpha_5 = math.acos(1 - 0.5 * (C / L2) ** 2)

    theta_1 = ((-alpha_1 + alpha_2 - math.pi / 2)) * THETA_FLIPS[leg_name][0] + OFFSETS[leg_name][0]
    theta_2 = (-(math.pi / 2 + alpha_3 - alpha_4) ) * THETA_FLIPS[leg_name][1] + OFFSETS[leg_name][1]
    theta_3 = ((alpha_5 - math.pi / 2)            ) * THETA_FLIPS[leg_name][2] + OFFSETS[leg_name][2]

    return theta_1, theta_2, theta_3

# ─────────────────────────────────────────────
# Motor configuration
#   waypoints: list of (time_s, (x, y, z)) tuples
#   limits:    per-joint (lo, hi) in radians
# ─────────────────────────────────────────────



Y_FLIP = {
    "FRONT_LEFT":  1,
    "FRONT_RIGHT": -1,
    "BACK_LEFT":   1,
    "BACK_RIGHT":  -1,
}

def transform_to_leg_frame(leg_name, bx, by, bz):
    y_sign = Y_FLIP[leg_name]
    home_x, home_y, home_z = HOME
    return (
        home_x + bx,
        home_y + y_sign * by,
        home_z + bz,
    )
    
    
    
BODY_WAYPOINTS = [
    (0.0, (0, 0, 0)),
    (1.0, (40, 0, 0)),
    (2.0, (40, 40, 0)),
    (3.0, (0, 40, 0)),
    (4.0, (0, 0, 0)),
]


def interpolate_body(t: float) -> tuple[float, float, float]:
    """Smooth step interpolate (x, y, z) body position over a list of (time, (x, y, z)) waypoints."""
    if t <= BODY_WAYPOINTS[0][0]: # if the time is before or at the waypoint start then go to waypoint start
        return BODY_WAYPOINTS[0][1]
    for i in range(len(BODY_WAYPOINTS) - 1): # for each waypoint
        t0, p0 = BODY_WAYPOINTS[i] # grab the waypoint we are at
        t1, p1 = BODY_WAYPOINTS[i + 1] # and the next one
        if t0 <= t <= t1: # if the time is between the waypoint start and end
            alpha = (t - t0) / (t1 - t0) # compute the interpolation fraction 
            alpha = 3*alpha**2 - 2*alpha**3 # use the formula 3 alpha ^ 2 - 2 alpha ^ 3
            positions = (
                p0[0] + alpha * (p1[0] - p0[0]),
                p0[1] + alpha * (p1[1] - p0[1]),
                p0[2] + alpha * (p1[2] - p0[2]),
            )
            return positions # return the interpolated
    return BODY_WAYPOINTS[-1][1] # if the time is after all the waypoints then hold the last waypoint
    


# I want to input a vector of <vx, vy> and the body move like that
# so it will take vx, vy, and output new body positions

# def BODY_MOVE_TO_LEG_WAYPOINTS(x, y, z, v, )

LEGS = {
    "FRONT_LEFT": {
        "motor_ids": (1, 2, 3),
        "waypoints": [
            (0.0, HOME),
            (1.0, offsetFromHome("FRONT_LEFT", -40, 0, 0)),
            (2.0, offsetFromHome("FRONT_LEFT", -40, 40, 0)),
            (3.0, offsetFromHome("FRONT_LEFT", 0, 40, 0)),
            (4.0, offsetFromHome("FRONT_LEFT", 0, 0, 0)),
            (5.0, offsetFromHome("FRONT_LEFT", 0, 0, 40)),
            (6.0, offsetFromHome("FRONT_LEFT", -40, 0, 40)),
            (7.0, offsetFromHome("FRONT_LEFT", -40, 40, 40)),
            (8.0, offsetFromHome("FRONT_LEFT", 0, 40, 40)),
            (9.0, offsetFromHome("FRONT_LEFT", 0, 0, 40)),
            (10.0, offsetFromHome("FRONT_LEFT", 0, 0, 0)),
            
            (11.0, offsetFromHome("FRONT_LEFT", -40, 0, 0)),
            (12.0, offsetFromHome("FRONT_LEFT", -40, -40, 0)),
            (13.0, offsetFromHome("FRONT_LEFT", 0, -40, 0)),
            (14.0, offsetFromHome("FRONT_LEFT", 0, 0, 0)),
            (15.0, offsetFromHome("FRONT_LEFT", 0, 0, 40)),
            (16.0, offsetFromHome("FRONT_LEFT", -40, 0, 40)),
            (17.0, offsetFromHome("FRONT_LEFT", -40, -40, 40)),
            (18.0, offsetFromHome("FRONT_LEFT", 0, -40, 40)),
            (19.0, offsetFromHome("FRONT_LEFT", 0, 0, 40)),
            (20.0, offsetFromHome("FRONT_LEFT", 0, 0, 0)),
            
            
            (21.0, (HOME[0],HOME[1], -80)),
            (24.0, (HOME[0],HOME[1], -80)),

        ],
        "limits": (
            (-math.radians(60),  0),              # joint 1
            (-math.radians(180), 0),              # joint 2
            (0,                  math.radians(105)),  # joint 3
        ),
    },
    "FRONT_RIGHT": {
        "motor_ids": (4, 5, 6),
        # "waypoints": [
        #     (0.0, HOME),
            
        #     (1.0, offsetFromHome(0, 40, 0)),
        #     (3.0, HOME),
        #                 (4.0, offsetFromHome(0, 40, 0)),
        #     (5.0, HOME),
        #                 (6.0, offsetFromHome(0, 40, 0)),
        #     (7.0, HOME),
        #     # (2.0, offsetFromHome(-40, 40, 0)),
        #     # (3.0, offsetFromHome(0, 40, 0)),
        #     # (4.0, offsetFromHome(0, 0, 0)),
        #     # (5.0, offsetFromHome(0, 0, 40)),
        #     # (6.0, offsetFromHome(-40, 0, 40)),
        #     # (7.0, offsetFromHome(-40, 40, 40)),
        #     # (8.0, offsetFromHome(0, 40, 40)),
        #     # (9.0, offsetFromHome(0, 0, 40)),
        #     # (10.0, offsetFromHome(0, 0, 0)),
        # ],
        "waypoints": [
            (0.0, HOME),
            (1.0, offsetFromHome("FRONT_RIGHT", -40, 0, 0)),
            (2.0, offsetFromHome("FRONT_RIGHT", -40, 40, 0)),
            (3.0, offsetFromHome("FRONT_RIGHT", 0, 40, 0)),
            (4.0, offsetFromHome("FRONT_RIGHT", 0, 0, 0)),
            (5.0, offsetFromHome("FRONT_RIGHT", 0, 0, 40)),
            (6.0, offsetFromHome("FRONT_RIGHT", -40, 0, 40)),
            (7.0, offsetFromHome("FRONT_RIGHT", -40, 40, 40)),
            (8.0, offsetFromHome("FRONT_RIGHT", 0, 40, 40)),
            (9.0, offsetFromHome("FRONT_RIGHT", 0, 0, 40)),
            (10.0, offsetFromHome("FRONT_RIGHT", 0, 0, 0)),
            
            (11.0, offsetFromHome("FRONT_RIGHT", -40, 0, 0)),
            (12.0, offsetFromHome("FRONT_RIGHT", -40, -40, 0)),
            (13.0, offsetFromHome("FRONT_RIGHT", 0, -40, 0)),
            (14.0, offsetFromHome("FRONT_RIGHT", 0, 0, 0)),
            (15.0, offsetFromHome("FRONT_RIGHT", 0, 0, 40)),
            (16.0, offsetFromHome("FRONT_RIGHT", -40, 0, 40)),
            (17.0, offsetFromHome("FRONT_RIGHT", -40, -40, 40)),
            (18.0, offsetFromHome("FRONT_RIGHT", 0, -40, 40)),
            (19.0, offsetFromHome("FRONT_RIGHT", 0, 0, 40)),
            (20.0, offsetFromHome("FRONT_RIGHT", 0, 0, 0)),
            (21.0, (HOME[0],HOME[1], -80)),
            (24.0, (HOME[0],HOME[1], -80)),
        ],
        "limits": (
            (0, math.radians(60)),
            (0,                  math.radians(180)),
            (-math.radians(105), 0),
        ),
    },
    "BACK_RIGHT": {
        "motor_ids": (7, 8, 9),
        # "waypoints": [
        #     (0.0, HOME),
            
        #     (1.0, offsetFromHome(0, 40, 0)),
        #     (3.0, HOME),
        #                 (4.0, offsetFromHome(0, 40, 0)),
        #     (5.0, HOME),
        #                 (6.0, offsetFromHome(0, 40, 0)),
        #     (7.0, HOME),
        # ],
        "waypoints": [
            (0.0, HOME),
            (1.0, offsetFromHome("BACK_RIGHT", -40, 0, 0)),
            (2.0, offsetFromHome("BACK_RIGHT", -40, 40, 0)),
            (3.0, offsetFromHome("BACK_RIGHT", 0, 40, 0)),
            (4.0, offsetFromHome("BACK_RIGHT", 0, 0, 0)),
            (5.0, offsetFromHome("BACK_RIGHT", 0, 0, 40)),
            (6.0, offsetFromHome("BACK_RIGHT", -40, 0, 40)),
            (7.0, offsetFromHome("BACK_RIGHT", -40, 40, 40)),
            (8.0, offsetFromHome("BACK_RIGHT", 0, 40, 40)),
            (9.0, offsetFromHome("BACK_RIGHT", 0, 0, 40)),
            (10.0, offsetFromHome("BACK_RIGHT", 0, 0, 0)),
            
            (11.0, offsetFromHome("BACK_RIGHT", -40, 0, 0)),
            (12.0, offsetFromHome("BACK_RIGHT", -40, -40, 0)),
            (13.0, offsetFromHome("BACK_RIGHT", 0, -40, 0)),
            (14.0, offsetFromHome("BACK_RIGHT", 0, 0, 0)),
            (15.0, offsetFromHome("BACK_RIGHT", 0, 0, 40)),
            (16.0, offsetFromHome("BACK_RIGHT", -40, 0, 40)),
            (17.0, offsetFromHome("BACK_RIGHT", -40, -40, 40)),
            (18.0, offsetFromHome("BACK_RIGHT", 0, -40, 40)),
            (19.0, offsetFromHome("BACK_RIGHT", 0, 0, 40)),
            (20.0, offsetFromHome("BACK_RIGHT", 0, 0, 0)),
            
            (21.0, (HOME[0],HOME[1], -80)),
            (24.0, (HOME[0],HOME[1], -80)),
        ],
        "limits": (
            (-math.radians(60), 0),
            (0, math.radians(180)),
            (-math.radians(105), 0),
        ),
    },
    "BACK_LEFT": {
        "motor_ids": (10, 11, 12),
        "waypoints": [
            (0.0, HOME),
            (1.0, offsetFromHome("BACK_LEFT", -40, 0, 0)),
            (2.0, offsetFromHome("BACK_LEFT", -40, 40, 0)),
            (3.0, offsetFromHome("BACK_LEFT", 0, 40, 0)),
            (4.0, offsetFromHome("BACK_LEFT", 0, 0, 0)),
            (5.0, offsetFromHome("BACK_LEFT", 0, 0, 40)),
            (6.0, offsetFromHome("BACK_LEFT", -40, 0, 40)),
            (7.0, offsetFromHome("BACK_LEFT", -40, 40, 40)),
            (8.0, offsetFromHome("BACK_LEFT", 0, 40, 40)),
            (9.0, offsetFromHome("BACK_LEFT", 0, 0, 40)),
            (10.0, offsetFromHome("BACK_LEFT", 0, 0, 0)),
            
            (11.0, offsetFromHome("BACK_LEFT", -40, 0, 0)),
            (12.0, offsetFromHome("BACK_LEFT", -40, -40, 0)),
            (13.0, offsetFromHome("BACK_LEFT", 0, -40, 0)),
            (14.0, offsetFromHome("BACK_LEFT", 0, 0, 0)),
            (15.0, offsetFromHome("BACK_LEFT", 0, 0, 40)),
            (16.0, offsetFromHome("BACK_LEFT", -40, 0, 40)),
            (17.0, offsetFromHome("BACK_LEFT", -40, -40, 40)),
            (18.0, offsetFromHome("BACK_LEFT", 0, -40, 40)),
            (19.0, offsetFromHome("BACK_LEFT", 0, 0, 40)),
            (20.0, offsetFromHome("BACK_LEFT", 0, 0, 0)),
            
            (21.0, (HOME[0],HOME[1], -80)),
            (24.0, (HOME[0],HOME[1], -80)),
        ],
        "limits": (
            (0, math.radians(60)),
            (-math.radians(180), 0),
            (0, math.radians(105)),
        ),
    },
}

# ─────────────────────────────────────────────
# Utilities
# ─────────────────────────────────────────────
def clamp(value: float, lo: float, hi: float) -> float:
    lo, hi = min(lo, hi), max(lo, hi)
    return max(lo, min(value, hi))

def radians_to_turns(rad: float) -> float:
    return rad * (GEAR_RATIO / (2 * math.pi))




def interpolate_xyz(t: float, waypoints: list) -> tuple[float, float, float, float, float, float]: # x, y, z, vx, vy, vz
    """Smooth step interpolate (x, y, z) over a list of (time, (x, y, z)) waypoints."""
    if t <= waypoints[0][0]: # if the time is before or at the waypoint start then go to waypoint start
        return (*waypoints[0][1], 0.0)
    for i in range(len(waypoints) - 1): # for each waypoint
        t0, p0 = waypoints[i] # grab the waypoint we are at
        t1, p1 = waypoints[i + 1] # and the next one
        if t0 <= t <= t1: # if the time is between the waypoint start and end
          
            alpha = (t - t0) / (t1 - t0) # compute the interpolation fraction 
            
            alpha = 3*alpha**2 - 2*alpha**3 # use the formula 3 alpha ^ 2 - 2 alpha ^ 3
            
            # derivative is 6 alpha - 6 alpha ^ 2

            
            positions = tuple(a + alpha * (b - a) for a, b in zip(p0, p1))
            velocity = tuple(6 * (alpha - alpha**2) * (b - a) / (t1 - t0) for a, b in zip(p0, p1))
            return (*positions, *velocity) # return the interpolated
    return (*waypoints[-1][1], 0.0, 0.0, 0.0) # if the time is after all the waypoints then hold the last waypoint
  


def get_next_body_position(position: tuple[float, float, float], velocity: tuple[float, float, float]) -> tuple[float, float, float, float, float, float]: # x, y, z, vx, vy, vz
    x, y, z = position
    vx, vy, vz = velocity
    return (x + vx, y + vy, z + vz, vx, vy, vz)

# ─────────────────────────────────────────────
# Main control loop
# ─────────────────────────────────────────────
async def main():
    # Flatten all motor ids across legs
    all_motor_ids = [mid for leg in LEGS.values() for mid in leg["motor_ids"]]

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

    controllers = {
        mid: moteus.Controller(id=mid, transport=transport, query_resolution=query)
        for mid in all_motor_ids
    }

    await transport.cycle([controllers[mid].make_stop() for mid in controllers])
    await asyncio.sleep(0.1)

    # duration = max(
    #     waypoints[-1][0]
    #     for leg in LEGS.values()
    #     for waypoints in [leg["waypoints"]]
    # )
    

    # duration = BODY_WAYPOINTS[-1][0]

    dt = 1.0 / CONTROL_HZ
    
    start_time = time.time()
    print("Running xyz waypoint controller...")
    
    body_world_coords = (0, 0, 0)

    try:
        while True:
            t = time.time() - start_time

            # if t > duration:
            #     if LOOP:
            #         start_time = time.time()
            #         continue
            #     else:
            #         break

            command = (10, 0, 0) # vx, vy in [mm / s]
            
            commands = []
            
            
            # stuff
            
            body_world_coords[0] = body_world_coords[0] + command[0]
            
            
            
            # xyz = get_next_body_position(body_world_coords, (command[0], command[1], command[2]))
            
            
            # body_world_coords = (xyz[0], xyz[1], xyz[2])
            
            

            for leg_name, leg in LEGS.items():
                x, y, z, vx, vy, vz = interpolate_xyz(t, leg["waypoints"])
                # xyz = transform_to_leg_frame(leg_name, *xyz) # flips the y axis on right side
                angles_0 = inverse_kin(leg_name, x, y, z)
                angles_1 = inverse_kin(leg_name, x + vx * dt, y + vy * dt, z + vz * dt)

                angle_velocities = tuple((a1 - a0) / dt for a0, a1 in zip(angles_0, angles_1))

                for motor_id, angle_rad, angle_velocity, (lo, hi) in zip(
                    leg["motor_ids"], angles_0, angle_velocities, leg["limits"]
                ):
                    angle_rad = clamp(angle_rad, lo, hi)
                    # print(motor_id)
                    # print(radians_to_turns(angle_rad))
                    
#                     1
# -0.08333333333333333
# 2
# -0.25
# 3
# 0.15919444444444447
                    commands.append(
                        controllers[motor_id].(
                            position=radians_to_turns(angle_rad),
                            velocity=radians_to_turns(angle_velocity),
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
        await transport.cycle([controllers[mid].make_stop() for mid in controllers])
        print("Motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())