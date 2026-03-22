#!/usr/bin/env python3
import odrive
from odrive.enums import *
import time
import csv
import os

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

def move_legs(target_positions, duration=5.0, ff_torque=[0, 0]):
    if len(target_positions) != len(axes):
        raise ValueError("Number of target positions must match number of axes")

    print(f"Moving legs to positions {target_positions} using MIT mode...")

    # --- Enable MIT mode ---
    for axis in axes:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        axis.controller.config.control_mode = 3   # MIT mode
        axis.controller.config.input_mode = 9     # TORQUE_RAMP
        axis.controller.config.torque_ramp_rate = 100
        axis.controller.input_mit_kp = 2
        axis.controller.input_mit_kd = 0.1

    timestep = 0.005
    start_time = time.time()

    # ---------------------------
    # Save CSV in Data Measurements folder
    # ---------------------------
    save_dir = "2 DOF PROTOTYPE/Data Measurements/Current Measurements"
    os.makedirs(save_dir, exist_ok=True)
    csv_path = os.path.join(save_dir, "current_log.csv")

    print(f"Saving current data to: {csv_path}")

    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        # Only save axis0 currents
        writer.writerow(["time", "axis0_odrive1_Iq", "axis0_odrive2_Iq", 
                         "axis0_odrive1_pos", "axis0_odrive2_pos"])

        while time.time() - start_time < duration:
            for axis, target, ff in zip(axes, target_positions, ff_torque):
                axis.controller.input_pos = target
                axis.controller.input_torque = ff

            t = time.time() - start_time
            iq0_odrive1 = axes[0].motor.current_control.Iq_measured
            iq0_odrive2 = axes[1].motor.current_control.Iq_measured
            pos0_odrive1 = axes[0].encoder.pos_estimate
            pos0_odrive2 = axes[1].encoder.pos_estimate

            writer.writerow([t, iq0_odrive1, iq0_odrive2, pos0_odrive1, pos0_odrive2])
            time.sleep(timestep)

    # Stop torque at the end
    for axis in axes:
        axis.controller.input_torque = 0

    # Print final positions
    for i, axis in enumerate(axes):
        print(f"Leg {i+1} final position: {axis.encoder.pos_estimate:.3f} turns")

# ---------------------------
# Example usage
# ---------------------------
move_legs([-1, -1])
