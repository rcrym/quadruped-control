import asyncio
import math
import time

import moteus
import moteus_pi3hat
import foxglove
from foxglove.schemas import FrameTransform, Timestamp, Quaternion, Vector3


# ---------------- USER CONFIG ----------------

WAYPOINTS = [
    (0.0,   0.0),
    (5.0,  -60.0),
    # (2.0, -20.0),
    # (3.0,  10.0),
    # (4.0,   0.0),
]

LOOP = True
GEAR_RATIO = 8.0
CONTROL_HZ = 200

ACCEL_LIMIT = 50.0
VEL_LIMIT = 50.0
MAX_TORQUE = 0.2

# ------------------------------------------------


def degrees_to_turns(deg):
    return deg * (GEAR_RATIO / 360.0)

def turns_to_degrees(turns):
    return turns * (360.0 / GEAR_RATIO)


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


def publish_motor_transform(position_turns):
    position_rad = position_turns * 2.0 * math.pi

    now = time.time_ns()
    ts = Timestamp(
        sec=now // 1_000_000_000,
        nsec=now % 1_000_000_000,
    )

    transform = FrameTransform(
        timestamp=ts,
        parent_frame_id="base_link",
        child_frame_id="leg_link",
        rotation=Quaternion(
            x=0.0,
            y=0.0,
            z=math.sin(position_rad / 2.0),
            w=math.cos(position_rad / 2.0),
        ),
        translation=Vector3(x=0.0, y=0.0, z=0.0),
    )

    foxglove.log("/tf", transform)


async def motion_task(controller):
    duration = WAYPOINTS[-1][0]
    dt = 1.0 / CONTROL_HZ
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

        await controller.set_position(
            position=position_turns,
            velocity=math.nan,
            accel_limit=ACCEL_LIMIT,
            velocity_limit=VEL_LIMIT,
            maximum_torque=MAX_TORQUE,
            watchdog_timeout=0.5,
        )

        await asyncio.sleep(dt)


async def telemetry_task(controller):
    while True:
        state = await controller.query()

        if state is not None:

            position = state.values[moteus.Register.POSITION]
            velocity = state.values[moteus.Register.VELOCITY]
            torque = state.values[moteus.Register.TORQUE]
            voltage = state.values[moteus.Register.VOLTAGE]

            q_current = state.values[moteus.Register.Q_CURRENT]
            d_current = state.values[moteus.Register.D_CURRENT]
            total_current = math.sqrt(q_current**2 + d_current**2)

            electrical_power = state.values[moteus.Register.POWER]
            mechanical_power = torque * velocity

            motor_temp = state.values[moteus.Register.MOTOR_TEMPERATURE]
            fault = state.values[moteus.Register.FAULT]

            telemetry = {
                "position_deg": turns_to_degrees(position),
                "velocity_deg_s": turns_to_degrees(velocity),
                "torque_Nm": torque,
                "bus_voltage_V": voltage,
                "q_current_A": q_current,
                "d_current_A": d_current,
                "total_current_A": total_current,
                "electrical_power_W": electrical_power,
                "mechanical_power_W": mechanical_power,
                "motor_temp_C": motor_temp,
                "fault": fault,
            }

            foxglove.log("/moteus/stats", telemetry)
            publish_motor_transform(position)

        await asyncio.sleep(0.01)


async def main():

    # Setup transport
    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: [1, 2, 3], 2: [4, 5 , 6], 3: [7, 8, 9], 4: [10,11,12]
        }
    )

    # Setup full query resolution (same as your original logger)
    query = moteus.QueryResolution()
    query.position = moteus.F32
    query.velocity = moteus.F32
    query.torque = moteus.F32
    query.voltage = moteus.F32
    query.q_current = moteus.F32
    query.d_current = moteus.F32
    query.power = moteus.F32
    query.motor_temperature = moteus.F32
    query.fault = moteus.INT8

    controller = moteus.Controller(
        id=10,
        transport=transport,
        query_resolution=query,
    )

    # Clear faults
    await transport.cycle([controller.make_stop()])
    await asyncio.sleep(0.1)

    foxglove.start_server(host="0.0.0.0", port=8765)
    print("Foxglove running at ws://localhost:8765")

    try:
        await asyncio.gather(
            motion_task(controller),
            telemetry_task(controller),
        )

    except KeyboardInterrupt:
        print("\nStopping...")

    finally:
        await transport.cycle([controller.make_stop()])
        print("Motor stopped.")


if __name__ == "__main__":
    asyncio.run(main())