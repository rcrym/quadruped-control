import asyncio
import math
import time

import moteus
import moteus_pi3hat


# ---------------- GLOBAL SETTINGS ----------------

GEAR_RATIO = 8.0
CONTROL_HZ = 200

ACCEL_LIMIT = 10.0
VEL_LIMIT = 10.0
MAX_TORQUE = 0.2

# ---------------- OSCILLATION SETTINGS ----------------
# Speed: oscillations per second (Hz). 0.5 = slow, 1.0 = normal, 2.0 = fast
SPEED = 0.5

# Amplitude in degrees (peak deviation from neutral)
SHOULDER_AMP = 20.0
KNEE_AMP = 20.0

# ---------------- GAIT PHASE ----------------
# Phase offset per leg in radians.
# Diagonal trot: FL+RR together, FR+RL offset by pi
LEG_PHASE = {
    "FL": 0.0,
    "FR": math.pi,
    "RR": 0.0,
    "RL": math.pi,
}

# ---------------- DIRECTION TOGGLES ----------------
# Flip the oscillation direction per leg per joint.
# +1 = normal, -1 = inverted.
# Adjust these if a leg swings backward when it should go forward.
LEG_DIRECTION = {
    #         shoulder  knee
    "FL": {"shoulder":  1, "knee":  1},
    "FR": {"shoulder": 1, "knee": -1},
    "RR": {"shoulder": -1, "knee": -1},
    "RL": {"shoulder":  1, "knee":  1},
}

# ---------------- NEUTRAL STANDING POSE ----------------
# (hip_deg, shoulder_deg, knee_deg)
NEUTRAL = {
    "FL": ( 30,  90, -52.5),
    "FR": (-30,  90,  52.5),
    "RR": ( 30, -90,  52.5),
    "RL": (-30,  90, -52.5),
}

# ---------------- HARD LIMITS ----------------
# These are never changed. Clamp fires every frame.
LIMITS = {
    "FL": {"hip": (0, 60),    "shoulder": (0, 180),   "knee": (-105, 0)},
    "FR": {"hip": (-60, 0),   "shoulder": (0, 180),   "knee": (0, 105)},
    "RR": {"hip": (0, 60),    "shoulder": (-180, 0),  "knee": (0, 105)},
    "RL": {"hip": (-60, 0),   "shoulder": (0, 180),   "knee": (-105, 0)},
}

# Motor ID mapping: leg -> (hip_id, shoulder_id, knee_id)
LEG_MOTORS = {
    "FL": (1,  2,  3),
    "FR": (4,  5,  6),
    "RR": (7,  8,  9),
    "RL": (10, 11, 12),
}

# -------------------------------------------------


def clamp(value, lo, hi):
    lo, hi = min(lo, hi), max(lo, hi)
    return max(lo, min(value, hi))


def degrees_to_turns(deg):
    return deg * (GEAR_RATIO / 360.0)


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

    all_motor_ids = [mid for ids in LEG_MOTORS.values() for mid in ids]

    controllers = {
        motor_id: moteus.Controller(
            id=motor_id,
            transport=transport,
            query_resolution=query,
        )
        for motor_id in all_motor_ids
    }

    # Clear faults
    await transport.cycle(
        [controllers[mid].make_stop() for mid in all_motor_ids]
    )
    await asyncio.sleep(0.1)

    dt = 1.0 / CONTROL_HZ
    omega = 2.0 * math.pi * SPEED

    start_time = time.time()
    print(f"Running | speed={SPEED} Hz | shoulder_amp=±{SHOULDER_AMP}° | knee_amp=±{KNEE_AMP}°")
    print("Directions:", {leg: LEG_DIRECTION[leg] for leg in LEG_DIRECTION})

    try:
        while True:
            t = time.time() - start_time
            commands = []

            for leg, (hip_id, shoulder_id, knee_id) in LEG_MOTORS.items():
                phase     = LEG_PHASE[leg]
                s_dir     = LEG_DIRECTION[leg]["shoulder"]
                k_dir     = LEG_DIRECTION[leg]["knee"]
                n_hip, n_shoulder, n_knee = NEUTRAL[leg]

                # Hip: fixed at neutral
                hip_deg = n_hip

                # Shoulder: sin, with direction flip
                shoulder_deg = n_shoulder + s_dir * SHOULDER_AMP * math.sin(omega * t + phase)

                # Knee: cos, with direction flip (90° offset from shoulder)
                knee_deg = n_knee + k_dir * KNEE_AMP * math.cos(omega * t + phase)

                # Hard limit clamp
                hip_deg      = clamp(hip_deg,      *LIMITS[leg]["hip"])
                shoulder_deg = clamp(shoulder_deg, *LIMITS[leg]["shoulder"])
                knee_deg     = clamp(knee_deg,     *LIMITS[leg]["knee"])

                for motor_id, angle_deg in [
                    (hip_id,      hip_deg),
                    (shoulder_id, shoulder_deg),
                    (knee_id,     knee_deg),
                ]:
                    commands.append(
                        controllers[motor_id].make_position(
                            position=degrees_to_turns(angle_deg),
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
            [controllers[mid].make_stop() for mid in all_motor_ids]
        )
        print("All motors stopped.")


if __name__ == "__main__":
    asyncio.run(main())