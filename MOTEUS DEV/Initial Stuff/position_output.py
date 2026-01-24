import asyncio
import moteus
import math

async def main():
    transport = moteus.get_singleton_transport()
    c1 = moteus.Controller(id=1, transport=transport)

    # Move motor to 0.5 turns at 0.2 turns/sec
    await transport.cycle([c1.make_position(position=0.5, velocity=0.2)])

    # Query position continuously
    while True:
        results = await transport.cycle([c1.make_position(position=math.nan, query=True)])
        pos = results[0].values[moteus.Register.POSITION]
        print(f"Motor position: {pos:.3f}")
        await asyncio.sleep(0.05)

asyncio.run(main())

