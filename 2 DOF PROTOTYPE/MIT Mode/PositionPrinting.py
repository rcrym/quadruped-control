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
# Continuous zero offset display (both actuators on one line)
# ---------------------------
print("Reading zero offsets for both actuators (axis0)...\nPress Ctrl+C to stop.")
try:
    while True:
        offset1 = odrives[0].axis0.encoder.pos_estimate
        offset2 = odrives[1].axis0.encoder.pos_estimate
        print(f"Actuator 1: {offset1:.6f} turns | Actuator 2: {offset2:.6f} turns")
        time.sleep(0.5)  # adjust refresh rate if needed
except KeyboardInterrupt:
    print("\nStopped reading zero offsets.")

    