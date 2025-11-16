#!/usr/bin/env python3
import odrive
from odrive.enums import *
import time

# ---------------------------
# ODrive Serial Numbers
# ---------------------------
serials = [
    "C73111693730",  # First ODrive
    "CD3B11693730"   # Second ODrive
]

odrives = []

# ---------------------------
# Connect to each ODrive
# ---------------------------
for serial in serials:
    print(f"Connecting to ODrive {serial}...")
    drv = odrive.find_any(serial_number=serial, timeout=10)
    odrives.append(drv)
    print(f"✅ Connected to {serial}, Vbus = {drv.vbus_voltage:.2f} V\n")

# ---------------------------
# Collect axis0 of all ODrives
# ---------------------------
axes = [drv.axis0 for drv in odrives]

def move_legs(target_positions, duration=2.0, ff_torque=[1.0,1.0]):
    if len(target_positions) != len(axes):
        raise ValueError("Number of target positions must match number of axes")

    print(f"Moving legs to positions {target_positions} using MIT mode...")

    # --- Enable MIT mode ---
    for axis in axes:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        axis.controller.config.control_mode = 3   # MIT mode
        axis.controller.config.input_mode = 9     # TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = 100
        axis.controller.input_mit_kp = 20
        axis.controller.input_mit_kd = 1

    timestep = 0.005
    start_time = time.time()

    while time.time() - start_time < duration:
        for axis, target, ff in zip(axes, target_positions, ff_torque):
            axis.controller.input_pos = target
            axis.controller.input_torque = ff
        time.sleep(timestep)

    # Stop torque at the end
    for axis in axes:
        axis.controller.input_torque = 0

    # Print final positions
    for i, axis in enumerate(axes):
        print(f"Leg {i+1} final position: {axis.encoder.pos_estimate:.3f}turns")

# ---------------------------
# Example usage
# ---------------------------
move_legs([1,0] )  # First leg to 1.22 turns, second leg to -0.5 turns

# def jump():
#     """
#     Perform a simple jump using move_to_position.
#     """
#     home_pos = [0,0]       # current or resting position
#     compress_pos = [1.3,-0.86]  # compress leg
#     jump_pos = [-1,0.426]          #home_pos + 0.3 lift leg (jump)

#     # 1️⃣ Compress leg
#     print("Compressing leg...")
#     move_legs(compress_pos)
#     time.sleep(1)  # short pause

#     # 2️⃣ Jump (extend leg quickly)
#     print("Extending leg for jump...")
#     move_legs(jump_pos)
#     time.sleep(0.05)

#     # 3️⃣ Return to home
#     print("Returning to home position...")
#     move_legs(home_pos)

#     print("Jump complete!")

# # Call the jump function
# jump()
