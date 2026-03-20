# from moteus_pi3hat import Pi3HatRouter

# # see https://github.com/mjbots/pi3hat/blob/master/lib/python/examples/imu_example.py
# async def get_imu_data(transport: Pi3HatRouter):
#   if args.mode == 'attitude':
#       imu_result = await transport.attitude()
#   elif args.mode == 'cycle':

#       # When request_attitude=True, the attitude is returned as a
#       # response from a "special" servo with ID -1 and the type
#       # moteus_pi3hat.CanAttitudeWrapper.
#       result = await transport.cycle([], request_attitude=True)
#       imu_result = [
#           x for x in result
#           if x.id == -1 and isinstance(x, moteus_pi3hat.CanAttitudeWrapper)][0]


from math import radians

import numpy as np

# figure it out by turning dog around
def apply_imu_rotation_correction(
    reported_roll: float, reported_pitch: float, reported_yaw: float
):
    roll = reported_pitch
    
    pitch = -(reported_roll + radians(90)) # pi3 hat is pitched by 90
    
    yaw = -reported_yaw

    return np.array([roll, pitch, yaw])
