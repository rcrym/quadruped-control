#!/usr/bin/env python3
import odrive
from odrive.enums import *
import time

# ---------------------------
# ODrive Serial Numbers
# ---------------------------
serials = [
    "C73111693730",  # First ODrive (shoulder)
    "CD3B11693730"   # Second ODrive (knee)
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

def move_legs(target_positions, duration=2.0, ff_torque=[0, 0], kd=0.1):
    if len(target_positions) != 2:
        raise ValueError("You must provide exactly 2 target positions (shoulder and knee)")

    print(f"Moving legs to positions {target_positions} with kd={kd}...")

    # --- Enable MIT mode ---
    for axis in axes:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        axis.controller.config.control_mode = 3   # MIT mode
        axis.controller.config.input_mode = 9     # TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = 100
        axis.controller.input_mit_kp = 2
        axis.controller.input_mit_kd = kd

    timestep = 0.005
    start_time = time.time()

    while time.time() - start_time < duration:
        # Set positions for both axes at the same time
        axes[1].controller.input_pos = target_positions[1]  # Knee
        axes[0].controller.input_pos = target_positions[0]  # Shoulder

        # Set torques for both axes at the same time
        axes[0].controller.input_torque = ff_torque[0]
        axes[1].controller.input_torque = ff_torque[1]

        time.sleep(timestep)

    # Stop torque at the end
    axes[0].controller.input_torque = 0
    axes[1].controller.input_torque = 0

    # Print final positions
    print(f"Shoulder final position: {axes[0].encoder.pos_estimate:.3f} turns")
    print(f"Knee final position: {axes[1].encoder.pos_estimate:.3f} turns")

# ---------------------------
# Jump sequence
# ---------------------------
def jump():
    home_pos = [0, 0]          # resting position
    compress_pos = [1.1, -1]  # compress leg
    jump_pos = [-1, 0]     # extend leg quickly

    # 1️⃣ Compress leg (kd = 1)
    print("Compressing leg...")
    move_legs(compress_pos, kd=1, ff_torque=[0.2, 0.2])
    time.sleep(1)

    # 2️⃣ Jump (kd = 0.1)
    print("Extending leg for jump...")
    move_legs(jump_pos, kd=0.1, ff_torque=[1, 1])
    time.sleep(0.05)

    # 3️⃣ Return to home (kd = 0.1)
    print("Returning to home position...")
    move_legs(home_pos, kd=0.1)

    print("Jump complete!")

# Call the jump function
jump()
