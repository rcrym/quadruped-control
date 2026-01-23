import asyncio
import moteus

async def main():
    transport = moteus.get_singleton_transport()
    c = moteus.Controller(id=1, transport=transport)

    # 1. Clear any old faults by sending a Stop
    await transport.cycle([c.make_stop()])
    await asyncio.sleep(0.1)

    print("Attempting to force Position Mode...")

    while True:
        # 2. Sending this command automatically requests Mode 10
        results = await transport.cycle([
            c.make_position(
                position=0.5,
                velocity=0.1,
                maximum_torque=2.0, # Must be > 0 to move
                ignore_position_bounds=True,
                query=True
            )
        ])

        if results:
            mode = int(results[0].values[moteus.Register.MODE])
            fault = int(results[0].values[moteus.Register.FAULT])
            
            if mode == 10:
                print(f"ACTIVE: Mode {mode} (Position) | Pos: {results[0].values[moteus.Register.POSITION]:.2f}")
            else:
                # If it's 1, look at the fault code
                print(f"STUCK: Mode {mode} (Stopped) | Fault Code: {fault}")

        await asyncio.sleep(0.02)

asyncio.run(main())