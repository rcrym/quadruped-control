import asyncio
import moteus
import moteus_pi3hat
import math
import time


# ---------------- USER CONFIG ----------------

# Waypoints: (time_in_seconds, angle_in_degrees)
WAYPOINTS = [
    (0.0,   15.0),
    (3.0,  -43.0),
    # (2.0, -20.0),
    # (3.0,  10.0),
    # (4.0,   0.0),
]

LOOP = True          # True = repeat forever, False = run once
GEAR_RATIO = 8.0     # motor turns per joint revolution
CONTROL_HZ = 50      # control loop frequency

# ------------------------------------------------


def degrees_to_turns(deg):
    return deg * (GEAR_RATIO / 360.0)


def interpolate(t, waypoints):
    """
    Linear interpolation between time-angle waypoints.
    Returns angle in degrees.
    """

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
            1: [1],
        }
    )

    controller = moteus.Controller(id=1, transport=transport)

    # Clear faults
    await transport.cycle([controller.make_stop()])
    await asyncio.sleep(0.1)

    duration = WAYPOINTS[-1][0]
    dt = 1.0 / CONTROL_HZ

    print("Starting trajectory...")

    try:
        start_time = time.time()

        while True:

            t = time.time() - start_time

            if t > duration:
                if LOOP:
                    start_time = time.time()
                    continue
                else:
                    break

            angle_deg = interpolate(t, WAYPOINTS)
            position_turns = degrees_to_turns(angle_deg)

            result = await transport.cycle([
                controller.make_position(
                    position=position_turns,
                    velocity=math.nan,
                    accel_limit=10.0,
                    velocity_limit=5.0,
                    maximum_torque=0.2,
                    watchdog_timeout=0.5,
                    query=True,
                )
            ])

            if result:
                r = result[0]
                pos = r.values[moteus.Register.POSITION]
                vel = r.values[moteus.Register.VELOCITY]
                print(f"t={t:.2f}s  cmd={angle_deg:.2f}°  pos={pos:.3f}  vel={vel:.3f}")

            await asyncio.sleep(dt)

    except KeyboardInterrupt:
        print("\nStopping motor...")

    finally:
        await transport.cycle([controller.make_stop()])
        print("Done.")


if __name__ == "__main__":
    asyncio.run(main())