# import asyncio
# import json
# import moteus
# import foxglove
# from foxglove.schemas import FrameTransform, Timestamp, Quaternion, Vector3
# import math
# import time

# def publish_motor_transform(position_rad):
#     now = time.time_ns()

#     ts = Timestamp(
#         sec=now // 1_000_000_000,
#         nsec=now % 1_000_000_000,
#     )

#     transform = FrameTransform(
#         timestamp=ts,
#         parent_frame_id="base_link",
#         child_frame_id="leg_link",
#         rotation=Quaternion(
#             x=0.0,
#             y=0.0,
#             z=math.sin(position_rad / 2.0),
#             w=math.cos(position_rad / 2.0),
#         ),
#         translation=Vector3(
#             x=0.0,
#             y=0.0,
#             z=0.0,
#         ),
#     )

#     foxglove.log("/tf", transform)

# async def main():
#     # 1. Initialize Moteus
#     c = moteus.Controller(id=1)
    
#     # 2. Start the Foxglove WebSocket server
#     # This runs in the background on the default port 8765
#     server = foxglove.start_server(host="0.0.0.0", port=8765)
#     print("Foxglove server started at ws://localhost:8765")

#     # try:
#     while True:
#         # Poll motor state
#         state = await c.set_stop(query=True)
        
#         if state:
#             # 3. Log data directly to a topic
#             # The SDK automatically handles JSON serialization for dicts
#             telemetry = {
#                 "position": state.values[moteus.Register.POSITION],
#                 "velocity": state.values[moteus.Register.VELOCITY],
#                 "torque": state.values[moteus.Register.TORQUE],
#                 "voltage": state.values[moteus.Register.VOLTAGE],
#             }

#             # Simple logging interface
#             foxglove.log("/moteus/stats", telemetry)
            
#             publish_motor_transform(telemetry["position"])
        
#         # High-frequency update loop
#         await asyncio.sleep(0.01) # 100Hz
            
            




#     # except Keyboard_Interrupt:
#     #     print("Shutting down...")

# if __name__ == "__main__":
#     asyncio.run(main())
import asyncio
import math
import time

import moteus
import foxglove
from foxglove.schemas import FrameTransform, Timestamp, Quaternion, Vector3


def publish_motor_transform(position_rad):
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


async def main():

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

    c = moteus.Controller(id=1, query_resolution=query)

    foxglove.start_server(host="0.0.0.0", port=8765)
    print("Foxglove running at ws://localhost:8765")

    while True:
        state = await c.set_stop(query=True)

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
                "position_rad": position,
                "velocity_rad_s": velocity,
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


if __name__ == "__main__":
    asyncio.run(main())