#!/usr/bin/env python3
import odrive
from odrive.enums import *
import time
import math

# ---------------------------
# ODrive Serial Numbers
# ---------------------------
serials = [
    "C73111693730",  # First ODrive  -> Knee?
    "CD3B11693730"   # Second ODrive -> Shoulder?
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
# Link lengths
# ---------------------------
L1 = 0.13
L2 = 0.13

# ---------------------------
# Conversion factor: turns → radians
# ---------------------------
TURN_TO_RAD = (2 * math.pi) / 8   # 8 turns per rotation

print("Reading joint positions...\nPress Ctrl+C to stop.")
try:
    while True:
        # Read encoder values (turns)
        knee_turns = odrives[0].axis0.encoder.pos_estimate
        shoulder_turns = odrives[1].axis0.encoder.pos_estimate
        
        # Convert to radians
        theta1 = shoulder_turns * TURN_TO_RAD
        theta2 = knee_turns * TURN_TO_RAD
        
        # Forward kinematics
        x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
        z = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)

        print(f"X: {-x:.4f} m | Z: {z:.4f} m | "
              f"Shoulder: {shoulder_turns:.4f} turns | Knee: {knee_turns:.4f} turns")

        time.sleep(0.5)

except KeyboardInterrupt:
    print("\nStopped reading positions.")
