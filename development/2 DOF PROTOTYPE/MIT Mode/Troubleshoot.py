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
# Check errors for axis0
# ---------------------------
for i, drv in enumerate(odrives, start=1):
    axis = drv.axis0
    drv.clear_errors()
    axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
    print(f"ODrive {i} axis0 errors:")
    print(f"  Axis error:      {axis.error}")
    print(f"  Motor error:     {axis.motor.error}")
    print(f"  Encoder error:   {axis.encoder.error}")
    print(f"  Controller error:{axis.controller.error}")
    print()
    offset1 = odrives[0].axis0.encoder.pos_estimate
    offset2 = odrives[1].axis0.encoder.pos_estimate
    print(offset1)
    print(offset2)