from math import cos, pi, sin

import numpy as np
from numpy.typing import NDArray
from robot.high_level_control.legs import legs


def rot2d(angle: float):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])
    # [ cos(angle), -sin(angle) ]
    # [ sin(angle), cos(angle) ]
    # multiply by a [x, y] vector to rotate it by the angle around the origin

# I'll use this
# https://encrypted-tbn0.gstatic.com/images?q=tbn:ANd9GcRfSp1hj56R1dQWG707qi8_IAGMIkBO_3z1Hg&s
# def rot3d(phi: float, theta: float, psi: float) -> NDArray[np.float64]:
# NOTE THIS IS RHR!
def rot3d(roll: float, pitch: float, yaw: float) -> NDArray[np.float64]:
    R_X = np.array([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    R_Y = np.array([[cos(pitch), 0, sin(pitch)], [0, 1, 0], [-sin(pitch), 0, cos(pitch)]])
    R_Z = np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])

    return R_Z @ R_Y @ R_X  # matrices are applied right to left so this is X Y then Z

def update_gait(t: float, v: NDArray[np.float64], omega: NDArray[np.float64]) -> dict[str, NDArray[np.float64]]:
    """
    t        : current time [s]
    v        : velocity vector np.array([vx, vy]) in body frame [m/s]
    omega_z  : yaw rate [rad/s], positive is turn left i.e. RHR
    """
    stride_period   = 1.0 # how long is a full stride cycle (stance + swing) in [s]. a foot returns to its original position every stride_period
    
    stance_ratio    = 0.5 # what fraction of a stride period is stancing
    
    swing_ratio     = (1.0 - stance_ratio) # what fraction of cycle time is swinging
    
    # not used for cycloidal stepping. the length of the step = 2pi * a and then swing height is derived and is 2 * a
    # swing_height   = 0.05 # what is the max height of a swing in [m]
    
        
    # LINEAR
    # in a stride, time stancing is (stride_period * stance_ratio)
    time_stancing = stride_period * stance_ratio
    # total movement during stance of the body is time_stancing * v
    stance_xyz_total = v * time_stancing
        
    # ROTATIONAL
    # total 3 axis rotation of the dog is omega * time_stancing
    # we will need to recover this distance during swing
    stance_r_total = omega * time_stancing
    
    
    foot_positions = {} # dictionary with leg names for keys ("FL") and values of np.array([x (m), y (m), z (m)]) foot positions in body frame

    for leg in legs: # for each leg (see legs.py for legs list creation)
        phase = (t / stride_period + leg.gait_offset) % 1.0 # phase goes from 0 to 1 every stride period. two of the legs diagonally have a 0.5 offset, meaning half a phase ahead of the other two, so they are 180° out of phase
        nom   = leg.nominal_pos_body_frame.copy() # copy the nominal feet positions so we don't actually change them


        if phase < stance_ratio: # if the phase is in the stance stage
            #  - STANCE -

            # LINEAR
            
            # we are going to move the feet backwards by stance_xyz_total
            # starting half of that ahead and ending half back (so that the foot moves under nominal)
            
            stance_xyz_start = stance_xyz_total / 2
            
            # this goes from 0 to 1 as the stance completes
            stance_phase = phase / stance_ratio  # Percent of how far we are into the stance

            offset_xyz_from_nominal_linear_contribution = stance_xyz_start - stance_xyz_total * stance_phase
            
            
            
            # ROTATIONAL
            
            stance_r_start = stance_r_total / 2
            offset_r_delta_from_nominal = stance_r_start - stance_r_total * stance_phase
            
            # this offset yaw angle needs to be converted to x y z displacements
            # so we unpack the angles and put into our 3D rotation matrix function
            rotation_matrix = rot3d(*offset_r_delta_from_nominal)
            
            # matrix multiply it with the rotation matrix
            feet_rotated = rotation_matrix @ nom
            
            # compute the x and y delta between the new feet rotated position and the nominal x and y
            offset_xyz_from_nominal_rotation_contribution = feet_rotated - nom

            # note that new_position is NOT accumulating here even though it kind of looks like it, because it is reset here to nominal every time step
            new_position     = nom.copy()
            new_position[0] += offset_xyz_from_nominal_linear_contribution[0] + offset_xyz_from_nominal_rotation_contribution[0] # total offset is linear + rotational contributions
            new_position[1] += (offset_xyz_from_nominal_linear_contribution[1] + offset_xyz_from_nominal_rotation_contribution[1]) # the y is the same but * the y sign flip if the leg has it
            # TODO either flip y in IK or here, and then be able to make commmand / keyboard control Y axis right being positive
            new_position[2] += offset_xyz_from_nominal_linear_contribution[2] + offset_xyz_from_nominal_rotation_contribution[2]

        else:
            #  - SWING -

            # total circle roll distance is the total stance distance since that's what we have to recover during the swing
            # that is stance_xyz_total and the xyz contributions of stance_r_total
            
            rotation_matrix = rot3d(*stance_r_total)
            feet_rotated = rotation_matrix @ nom
            stance_xyz_total_from_rotation = feet_rotated - nom
            
            swing_vector = stance_xyz_total + stance_xyz_total_from_rotation # add xyz vector from lateral plus xyz vector from rotation
            
            # we'll pretend it starts at zero and then offset it by half later
            
            # this goes from 0 to 1 as the swing completes
            swing_phase = (phase - stance_ratio) / (swing_ratio)  # Percent of how far we are into the swing

            # theta 0 -> 2 pi as circle rolls / swing completes
            theta = 2 * pi * swing_phase

            a = swing_vector / (2 * pi) # the a of each dimension
            
            # XY part, the XY coordinates of the circle trace
            
            circle_xy = a[:2] * (theta - sin(theta))
            
            swing_start_xy = -swing_vector[:2] / 2
            
            offset_xy = swing_start_xy + circle_xy
            
            
            # Z part, the Z coord of the circle trace
            
            # circle_z = a[2] * (1 - cos(theta))
            # hm no that would be zero if the a leg doesn't step in z
            circle_z = np.linalg.norm(a) * (1 - cos(theta))
            
            swing_start_z = -swing_vector[2] / 2
            
            swing_z = swing_vector[2] * swing_phase
            
            offset_z = swing_start_z + swing_z + circle_z
            
            # print(offset_z)
            
            new_position = nom.copy()
            
            new_position[0] += offset_xy[0]
            new_position[1] += offset_xy[1]
            # new_position[2] += offset_z + swing_height * sin(pi * swing_phase)
            new_position[2] += offset_z
            

            # # time_swinging = stride_period * swing_ratio
            # # total movement during swing of the body is time_swinging * v
            # # swing_xyz_total = v * time_swinging 
            
            # # but this is irrelevant because the swing is in the air and it actually has to recover from the stance
            # # so
            
            # # time_stancing = stride_period * stance_ratio # like before
            
            # # # total movement during stance of the body is time_stancing * v
            # # stance_xyz_total = v * time_stancing
            
            # # so we are going to move the feet forwards that amount.
            # # starting half of that behind and ending half ahead (so that the foot moves under nominal)
            
            # # start at where the stance ends
            # stance_xyz_end = -stance_xyz_total / 2
            
            # # this goes from 0 to 1 as the swing completes
            # swing_phase = (phase - stance_ratio) / (swing_ratio)  # Percent of how far we are into the swing

            # # now we are adding instead of subtracting to eventually reach stance_xyz_start
            # offset_xyz_from_nominal_linear_contribution = stance_xyz_end + stance_xyz_total * swing_phase            
            
            
            
            # # ROTATIONAL
            
            # # similar idea, starting half behind and ending half ahead
            
            # stance_r_start = -stance_r_total / 2
            # offset_r_delta_from_nominal = stance_r_start + stance_r_total * swing_phase
            
            # # this offset yaw angle needs to be converted to x y z displacements
            # # so we unpack the angles and put into our 3D rotation matrix function
            # rotation_matrix = rot3d(*offset_r_delta_from_nominal)
            
            # # matrix multiply it with the rotation matrix
            # feet_rotated = rotation_matrix @ nom
            
            # # compute the x and y delta between the new feet rotated position and the nominal x and y
            # offset_xyz_from_nominal_rotation_contribution = feet_rotated - nom


            # # Now we also need to add the cycloidal step
            # # https://i.ytimg.com/vi/KCZjoCJZ89A/maxresdefault.jpg
            
            # # and the cycloid rolls it goes from 0 to 2pi * a
            # # swing phase goes from 0 to 1
            # circle_rolled = 2 * pi * swing_phase
            
            
            # X_offset = offset_xyz_from_nominal_linear_contribution[0] + offset_xyz_from_nominal_rotation_contribution[0] # total offset is linear + rotational contributions

            # Y_offset = (offset_xyz_from_nominal_linear_contribution[1]  + offset_xyz_from_nominal_rotation_contribution[1]) * leg.y_sign_flip # the y is the same but * the y sign flip if the leg has it

            # Z_offset = offset_xyz_from_nominal_linear_contribution[2] + offset_xyz_from_nominal_rotation_contribution[2]

            # # total_circle_rolling_vec = X_offset + Y_offset
            
            # # dont do this actually treat it as a vector so its like a vector cycloid
            # # total_circle_rolling_dist = np.linalg.norm(total_circle_rolling_vec)


            # # the x is a cycloid with X offset as the circle length
            # # the y is a cycloid with Y offset as the circle length
            
            # # total_circle_rolling_vec = [X_offset, Y_offset]
            
            # total_circle_rolling_vec = X_offset + Y_offset
            
            # total_circle_rolling_a_components = total_circle_rolling_vec / (2 * pi)
            
            # total_circle_rolling_dist = np.linalg.norm(total_circle_rolling_vec)
            # # a is circle radius
            # a = total_circle_rolling_dist / (2 * pi)
            
            # # circles roll same speed and both 0 -> 2pi
            # theta = 2 * pi * swing_phase
            
            
            # # Y ACTUALLY BECOME Z
            
            
            
            # x = total_circle_rolling_a_components[0] * (theta - sin(theta)) # use x part of a
            # y = total_circle_rolling_a_components[1] * (theta - sin(theta)) # use y part of a
            
            # z = a * (1 - cos(theta))  # for the z we'll use the full dist

            # # circle center would be (swing_phase * total_circle_rolling_dist, a)
            # # peak step height is (pi * a, 2 * a)
            
            # new_position     = nom
            # new_position[0] += x # 3d cycloid x
            # new_position[1] += y # 3d cycloid y

            # new_position[2] += Z_offset + z
            
            
            # # no no use 3D cycloid
            
            # # oh fuck the offset isnt what we're moving
            
            # # more simple version
            # # new_position[2] += offset_xyz_from_nominal_linear_contribution[2] + offset_xyz_from_nominal_rotation_contribution[2] + swing_height * sin(pi * swing_phase)






            # # same logic as stance but now start at end of stance, imagine stance_phase is 1
            # # lin_offset = -step_xy * stance_phase + (step_xy * stance_ratio / 2)
            # # lin_offset = -step_xy * 1 + (step_xy * stance_ratio / 2)
            # # lin_offset = -step_xy + (step_xy * stance_ratio / 2)
            
            # offset_xyz_from_nominal_linear_contribution = 
            
            # offset_xyz_from_nominal_linear_contribution = -(stride_xy * swing_ratio / 2) + stride_xy * stance_phase

            # offset_r_delta_from_nominal = -stride_yaw * stance_phase + (stride_yaw * swing_ratio / 2)
            # rot_xy    = rot2d(offset_r_delta_from_nominal) @ nom[:2] - nom[:2]

            # new_position     = nom
            # new_position[0] += offset_xyz_from_nominal_linear_contribution[0] + rot_xy[0]
            # new_position[1] += (offset_xyz_from_nominal_linear_contribution[1] + rot_xy[1]) * leg.y_sign_flip
            
            # more simple swing using the k = 2 * pi / wavelength, wavelength = 2 * swing_phase, A*sin(k) -> swing_height * sin(pi * swing_phase)
            # this way you can control the swing height. you cant with the cycloid or you'd break the shape
            # new_position[2]  = nom[2] + swing_height * sin(pi * swing_phase)

        foot_positions[leg.name] = new_position
        
    return foot_positions