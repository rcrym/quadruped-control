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

def move_legs(target_positions, ff_torque={"knee": 0, "shoulder": 0}, kp={"knee": 1, "shoulder": 1} , kd={"knee": 0, "shoulder": 0} ):
    if len(target_positions) != 2:
        raise ValueError("You must provide exactly 2 target positions (shoulder and knee)")

    print(f"Moving legs to positions {target_positions}")

    # --- Enable MIT mode ---
    for axis in axes:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        axis.controller.config.control_mode = 3   # MIT mode
        axis.controller.config.input_mode = 9     # TORQUE_RAMP
        axis.motor.config.current_lim = 2

    knee = axes[0]
    shoulder = axes[1]
    knee.controller.config.torque_ramp_rate = 100
    knee.controller.input_mit_kp = kp["knee"]
    knee.controller.input_mit_kd = kd["knee"]

    shoulder.controller.config.torque_ramp_rate = 100
    shoulder.controller.input_mit_kp = kp["shoulder"]
    shoulder.controller.input_mit_kd = kd["shoulder"]

    timestep = 0.005
    start_time = time.time()

    # while time.time() - start_time < duration:
        # Set positions for both axes at the same time
    knee.controller.input_pos = target_positions["knee"]  # Knee
    shoulder.controller.input_pos = target_positions["shoulder"]  # Shoulder 

        # Set torques for both axes at the same time
    knee.controller.input_torque = ff_torque["knee"]
    shoulder.controller.input_torque = ff_torque["shoulder"]

        # time.sleep(timestep)

    # Stop torque at the end
    knee.controller.input_torque = 0
    shoulder.controller.input_torque = 0

    # Print final positions
    print(f"Shoulder final position: {axes[0].encoder.pos_estimate:.3f} turns")
    print(f"Knee final position: {axes[1].encoder.pos_estimate:.3f} turns")

# ---------------------------
# Jump sequence
# ---------------------------
def jump():

    for i in range(10):
    
        home_pos = {"knee": 0.5, "shoulder": -0.7}          # resting position
        compress_pos = {"knee": 1.1, "shoulder": -1.2}  # compress leg
        compress_midair_pos = {"knee": 1.2, "shoulder": -1.2}  # compress leg
        jump_pos = {"knee": -0.8, "shoulder": 0}     # extend leg quickly

        # 1️⃣ Compress leg (kd = 1)
        print("Compressing leg...")
        move_legs(compress_pos, kp={"knee": 1, "shoulder": 1}, kd={"knee": 0.2, "shoulder": 0.2}, ff_torque={"knee": 0, "shoulder": 0})
        time.sleep(1)

        # 2️⃣ Jump (kd = 0.1)
        print("Extending leg for jump...")
        move_legs(jump_pos, kp={"knee": 20, "shoulder": 4}, kd={"knee": 0, "shoulder": 0},ff_torque={"knee": 0, "shoulder": 0})
        time.sleep(0.25)

        # 1️⃣ Compress leg (kd = 1)
        print("Compressing leg...")
        move_legs(compress_midair_pos, kp={"knee": 1, "shoulder": 1}, kd={"knee": 0.1, "shoulder": 0.1}, ff_torque={"knee": 0, "shoulder": 0})
        time.sleep(0.2)

        # 3️⃣ Return to home (kd = 0.1)
        print("Returning to home position...")
        move_legs(home_pos, kp={"knee": 20, "shoulder": 4}, kd={"knee": 0.1, "shoulder": 0.1}, ff_torque={"knee": 0, "shoulder": 0})

        print("Jump complete!")

        time.sleep(1)

# Call the jump function
jump()
