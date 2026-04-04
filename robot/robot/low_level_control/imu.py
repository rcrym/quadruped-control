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
import math

from moteus_pi3hat import CanAttitudeWrapper, Pi3HatRouter
import moteus_pi3hat
import numpy as np
from robot.config import IMU_READ_IN_CYCLE, DEBUG_IMU

async def get_imu_data(transport: Pi3HatRouter, last_imu_result: CanAttitudeWrapper | None):
    imu_result = await transport.attitude()
    if imu_result is not None:
        last_imu_result = imu_result
    return last_imu_result

# figure it out by turning dog around
def apply_imu_rotation_correction(
    reported_roll: float, reported_pitch: float, reported_yaw: float
):
    
    # X is pitch, Y is roll, Z is yaw
    print("reported imu euler angles (rad):", reported_roll, reported_pitch, reported_yaw)
    
    
    x = reported_roll + radians(90)  # pi3 hat is pitched by 90

    y = -reported_pitch  # pi3 hat is pitched by 90

    z = -reported_yaw





    return np.array([x, y, z])


imu_offset_body = np.array([53.25000 / 1000, 58.60000 / 1000, 0.0])  # in meters, in body frame after mounting correction


def apply_imu_rotation_correction_accel_mps2(
    reported_accel_x_mps2: float, reported_accel_y_mps2: float, reported_accel_z_mps2: float):
    x = -reported_accel_x_mps2
    y = -reported_accel_y_mps2
    z = reported_accel_z_mps2
    accel_body = np.array([x, y, z])
    return accel_body

def apply_imu_rotation_correction_dps_to_rad_s(
    reported_roll_dps: float, reported_pitch_dps: float, reported_yaw_dps: float
):
    
    
    
    
    x = -reported_pitch_dps

    y = -reported_roll_dps

    z = reported_yaw_dps
    
    
    return np.array([math.radians(x), math.radians(y), math.radians(z)])





import numpy as np
from scipy.spatial.transform import Rotation

def projected_gravity(quat_wxyz):
    # quat is w,x,y,z
    r = Rotation.from_quat([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]])  # scipy uses xyzw
    gravity_world = np.array([0, 0, -1])
    return r.inv().apply(gravity_world)


# def process_imu(accel_raw, omega_dps, quat_wxyz, mounting_rotation, imu_offset_body):
#     """
#     mounting_rotation: scipy Rotation object for IMU mounting correction
#     imu_offset_body: offset from CoM in body frame (after mounting correction)
#     """
#     # step 1: convert to rad/s
#     omega_raw = np.array(omega_dps) * (np.pi / 180.0)
    
#     # step 2: apply mounting rotation to get body frame quantities
#     accel_body = mounting_rotation.apply(accel_raw)
#     omega_body = mounting_rotation.apply(omega_raw)
    
#     # step 3: offset correction in body frame
#     centripetal = np.cross(omega_body, np.cross(omega_body, imu_offset_body))
#     accel_corrected = accel_body - centripetal
    
#     # step 4: projected gravity using corrected quaternion
#     # need to combine mounting rotation into quaternion too
#     proj_grav = projected_gravity(quat_wxyz, mounting_rotation)
    
#     return accel_corrected, omega_body, proj_grav




# def apply_imu_rotation_correction_dps_to_rad_s(
#     reported_roll_dps: float, reported_pitch_dps: float, reported_yaw_dps: float
# ):
    
    
    
    
#     roll = reported_pitch_dps

#     pitch = -reported_roll_dps

#     yaw = -reported_yaw_dps

#     return np.array([math.radians(roll), math.radians(pitch), math.radians(yaw)])


# takes controller commands if talking to
async def cycle_commands_and_update_IMU(
    last_imu_result: CanAttitudeWrapper | None,
    controller_commands: list,
    transport: Pi3HatRouter,
):

    if IMU_READ_IN_CYCLE:
        # When request_attitude=True, the attitude is returned as a
        # response from a "special" servo with ID -1 and the type
        # moteus_pi3hat.CanAttitudeWrapper.
        result = await transport.cycle(controller_commands, request_attitude=True)
        # imu_result = [
        #     x for x in result
        #     if x.id == -1 and isinstance(x, moteus_pi3hat.CanAttitudeWrapper)][0]

        # this version uses () so that it's a generator then we will take the first that meets the condition with next() with the default being None
        # instead of creating whole new list of everything that meets condition and could be empty which would mean the [0] is out of bounds and causes a crash
        imu_result = next(
            (
                x
                for x in result
                if x.id == -1 and isinstance(x, moteus_pi3hat.CanAttitudeWrapper)
            ),
            None,
        )
    else:
        # request imu and then cycle commands
        imu_result = await transport.attitude()
        await transport.cycle(controller_commands, request_attitude=False)
        
    if imu_result is not None:
        # we got something this time
        # update the last_imu
        last_imu_result = imu_result

    if last_imu_result is not None:
        return last_imu_result
        # have we ever got anything
        # we'll use the last_imu everytime because it was either the last time we got something
        # or it was just now we got something

