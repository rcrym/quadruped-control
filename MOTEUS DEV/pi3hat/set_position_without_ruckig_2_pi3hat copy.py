import asyncio
import moteus
import moteus_pi3hat

async def main():
    transport = moteus_pi3hat.Pi3HatRouter(servo_bus_map={1:[1,3]})
    c1 = moteus.Controller(id=1, transport=transport)
    c3 = moteus.Controller(id=3, transport=transport)

    while True:
        try:
            results = await asyncio.wait_for(
                transport.cycle([
                    c1.make_stop(query=True),
                    c3.make_stop(query=True),
                ]),
                timeout=1.0
            )
        except asyncio.TimeoutError:
            print("❌ TIMEOUT: one motor did not reply")
            break

        print("OK:",
              results[0].values[moteus.Register.POSITION],
              results[1].values[moteus.Register.POSITION]
              )

        await asyncio.sleep(0.1)

asyncio.run(main())
