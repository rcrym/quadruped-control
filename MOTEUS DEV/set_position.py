import asyncio
import moteus

async def main():
    # Create the communication transport
    transport = moteus.get_singleton_transport()  # default CAN/USB transport
    c1 = moteus.Controller(id=1, transport=transport)

    # Command the motor to position 0.5 turns
    await transport.cycle([c1.make_position(position=0.5, velocity=0.2)])
    print("Motor moved to position 0.5 turns")

asyncio.run(main())
