import asyncio
import math
import time

import moteus
import foxglove

from foxglove.schemas import (
    FrameTransform,
    Timestamp,
    Quaternion,
    Vector3,
    SceneEntity,
    SceneUpdate,
    SpherePrimitive,
    Color,
)

# -------------------------------------------------
# 🔧 USER CONFIG
# ---------79----------------------------------------
L1 = 0.0795   # hip offset (m)
L2 = 0.12   # upper leg (m)
L3 = 0.12   # lower leg (m)

UPDATE_RATE_HZ = 100


# -------------------------------------------------
# 🧠 Forward Kinematics
# -------------------------------------------------
def forward_kinematics(theta1, theta2, theta3, l1, l2, l3):

    # Planar leg projection
    r = (
        l1
        + l2 * math.cos(theta2)
        + l3 * math.cos(theta2 + theta3)
    )

    z = (
        -l2 * math.sin(theta2)
        -l3 * math.sin(theta2 + theta3)
    )
    
    # z = l2 * math.sin(theta2) + l3 * math.sin(theta2 + theta3)

    # Apply hip yaw
    x = r * math.cos(theta1)
    y = r * math.sin(theta1)

    return x, y, z


# -------------------------------------------------
# 📡 Publish Transform
# -------------------------------------------------
def publish_transform(parent, child, x, y, z):

    now = time.time_ns()

    ts = Timestamp(
        sec=now // 1_000_000_000,
        nsec=now % 1_000_000_000,
    )

    transform = FrameTransform(
        timestamp=ts,
        parent_frame_id=parent,
        child_frame_id=child,
        translation=Vector3(x=x, y=y, z=z),
        rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
    )

    foxglove.log("/tf", transform)


# -------------------------------------------------
# 🟢 Publish Foot Sphere (ONLY ONCE)
# -------------------------------------------------
def publish_foot_marker():

    now = time.time_ns()

    ts = Timestamp(
        sec=now // 1_000_000_000,
        nsec=now % 1_000_000_000,
    )

    sphere = SpherePrimitive(
        size=Vector3(x=0.04, y=0.04, z=0.04),  # diameter
        color=Color(r=0.2, g=0.8, b=1.0, a=1.0),
    )

    entity = SceneEntity(
        id="foot",
        frame_id="foot_link",
        timestamp=ts,
        spheres=[sphere],
    )

    update = SceneUpdate(entities=[entity])

    foxglove.log("/scene", update)

GEAR_RATIO = 8.0
def turns_to_radian(turns):
    return turns * (2 * math.pi / GEAR_RATIO)

# -------------------------------------------------
# 🐕 Main Loop
# -------------------------------------------------
async def main():

    query = moteus.QueryResolution()
    query.position = moteus.F32

    c1 = moteus.Controller(id=1, query_resolution=query)
    c2 = moteus.Controller(id=2, query_resolution=query)
    c3 = moteus.Controller(id=3, query_resolution=query)

    foxglove.start_server(host="0.0.0.0", port=8765)
    print("Foxglove running at ws://localhost:8765")

    # Publish sphere once
    publish_foot_marker()

    dt = 1.0 / UPDATE_RATE_HZ

    while True:

        s1 = await c1.set_stop(query=True)
        s2 = await c2.set_stop(query=True)
        s3 = await c3.set_stop(query=True)

        if s1 and s2 and s3:

            # moteus POSITION is in turns → convert to radians
            t1 = turns_to_radian(s1.values[moteus.Register.POSITION])
            t2 = turns_to_radian(s2.values[moteus.Register.POSITION])
            t3 = turns_to_radian(s3.values[moteus.Register.POSITION])

            x, y, z = forward_kinematics(t1, t2, t3, L1, L2, L3)

            publish_transform("base_link", "foot_link", x, y, z)

        await asyncio.sleep(dt)


if __name__ == "__main__":
    asyncio.run(main())