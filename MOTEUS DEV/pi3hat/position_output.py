import asyncio
import moteus
import math
import moteus_pi3hat

async def main():
    # transport = moteus.get_singleton_transport()
    
    # c1 = moteus.Controller(id=10, transport=transport)
    # c2 = moteus.Controller(id=2, transport=transport)
    # c3 = moteus.Controller(id=3, transport=transport)
    transport = moteus_pi3hat.Pi3HatRouter(
    servo_bus_map={
    # 1: [1, 2, 3],
    1: [1, 2, 3]
                       },  # Map servo IDs to Pi3Hat buses
    )
    
    c1 = moteus.Controller(id=1, transport=transport)
    
    # Move motor to 0.5 turns at 0.2 turns/sec
    await transport.cycle([
        c1.make_position(position=0.0, velocity=math.nan),
        # c2.make_position(position=0.0, velocity=math.nan),
        # c3.make_position(position=0.0, velocity=math.nan)
        ])


    # Query position continuously
    while True:
        
        results = await transport.cycle([
            c1.make_position(position=math.nan, velocity=math.nan, query=True),
            # c2.make_position(position=math.nan, velocity=math.nan, query=True),
            # c3.make_position(position=math.nan, velocity=math.nan, query=True)
            ])
        
        pos1 = results[0].values[moteus.Register.POSITION] * (360 / 8)
        # pos2 = results[1].values[moteus.Register.POSITION] * (360 / 8)
        # pos3 = results[2].values[moteus.Register.POSITION] * (360 / 8)
       
        # print(f"Knee Position: {pos1:.2f} deg, Shoulder Position: {pos2:.2f} deg, Hip Position: {pos3:.2f} deg")
        print(f"Position: {pos1:.2f} deg")
        
        await asyncio.sleep(0.05)

asyncio.run(main())


# beginning crouch: Knee Position: 5.48 deg, Shoulder Position: 27.18 deg, Hip Position: 1.65 deg
# jump extension: Knee Position: -84.67 deg, Shoulder Position: 65.07 deg, Hip Position: -15.74 deg
# side crouch/landing: Knee Position: 8.72 deg, Shoulder Position: 11.11 deg, Hip Position: -41.16 deg


# CROUCH: Knee Position: 9.06 deg, Shoulder Position: 4.94 deg
# EXTEND: Knee Position: -74.81 deg, Shoulder Position: 68.96 deg



# knee: 15 deg to -80 deg

# offset: 15 degrees


# #1: pos: 15 deg, 100 deg

# 15 to -80 deg
