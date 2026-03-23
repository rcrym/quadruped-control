import asyncio
import readchar
import numpy as np
from numpy.typing import NDArray

from robot.config import LIN_VEL_MAX, ROT_VEL_MAX

# note that I think pressing w and then d would cause diagonal. press anything else to reset


async def keyboard_task(v: NDArray[np.float64], omega: NDArray[np.float64]):
    loop = asyncio.get_event_loop()

    while True:
        key = await loop.run_in_executor(None, readchar.readkey)
        if key == "w":
            v[0] = LIN_VEL_MAX[0]
        elif key == "s":
            v[0] = -LIN_VEL_MAX[0]
        elif key == "a":
            v[1] = -LIN_VEL_MAX[
                1
            ]  # TODO if these are backwards irl then need to fix y flips
        elif key == "d":
            v[1] = LIN_VEL_MAX[1]
        elif key == readchar.key.SPACE:
            v[2] = LIN_VEL_MAX[2]

        # remember the order is roll, pitch, yaw. RHR
        elif key == readchar.key.LEFT:
            omega[1] = -ROT_VEL_MAX[2]  # left is negative roll
        elif key == readchar.key.RIGHT:
            omega[1] = ROT_VEL_MAX[2]  # right is positive roll
        elif key == readchar.key.DOWN:
            omega[1] = ROT_VEL_MAX[1]  # down is pitch up
        elif key == readchar.key.UP:
            omega[1] = -ROT_VEL_MAX[1]  # up is pitch down
        elif key == "q":  # q is yaw left
            omega[2] = ROT_VEL_MAX[2]
        elif key == "e":  # e is yaw right
            omega[2] = -ROT_VEL_MAX[2]

        elif key == "x":
            raise KeyboardInterrupt
        else:
            v[:] = 0
            omega[:] = 0
