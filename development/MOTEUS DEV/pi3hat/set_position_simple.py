import asyncio
import moteus
import moteus_pi3hat
import math


async def main():
    # Map motor ID 1 to Pi3Hat bus 1
    transport = moteus_pi3hat.Pi3HatRouter(
        servo_bus_map={
            1: [1],   # bus 1 → motor ID 1
        }
    )

    controller = moteus.Controller(id=1, transport=transport)

    # Clear faults
    await transport.cycle([controller.make_stop()])
    await asyncio.sleep(0.1)

    # ---- SET YOUR TARGET POSITION HERE ----
    target_degrees = 15.0
    target_turns = target_degrees * (8.0 / 360.0)
    # ---------------------------------------

    print(f"Moving motor to {target_degrees} degrees ({target_turns:.4f} turns)")

    try:
        while True:
            result = await transport.cycle([
                controller.make_position(
                    position=target_turns,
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
                fault = r.values[moteus.Register.FAULT]

                print(f"pos={pos:.4f}  vel={vel:.4f}  fault={fault}")

            await asyncio.sleep(0.02)  # 50 Hz

    except KeyboardInterrupt:
        print("\nStopping motor...")

    finally:
        await transport.cycle([controller.make_stop()])
        print("Done.")


if __name__ == "__main__":
    asyncio.run(main())