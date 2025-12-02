#!/usr/bin/env python3
import csv
import os
import odrive
from odrive.enums import *
import time
import math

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


def inverse_kinematics(x, z, L1, L2):
    # Distance from shoulder to foot
    d = math.sqrt(x**2 + z**2)
    
    # Check if reachable
    if d > L1 + L2 or d < abs(L1 - L2):
        return None  # can't reach
    
    # Knee angle (elbow up or down — pick one)
    cos_theta2 = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)
    theta2 = math.acos(cos_theta2)  # or -math.acos for other solution
    
    # Shoulder angle
    alpha = math.atan2(z, x)  # angle to target (adjust signs for your convention)
    beta = math.acos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
    theta1 = alpha - beta  # or alpha + beta for other solution
    
    
    return theta1, theta2



# ---------------------------
# Collect axis0 of all ODrives
# ---------------------------
axes = [drv.axis0 for drv in odrives]



def move_legs_sine(amplitude_knee=1.0, amplitude_shoulder=0.5, freq=0.5, duration=5.0, ff_torque={"knee":0, "shoulder":0}, kp={"knee":1,"shoulder":1}, kd={"knee":0,"shoulder":0}):
    print(f"Moving legs with sine wave: knee_amp={amplitude_knee}, shoulder_amp={amplitude_shoulder}, freq={freq} Hz")

    # --- Enable MIT mode ---
    for axis in axes:
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        axis.motor.config.current_lim = 6
        axis.controller.config.input_filter_bandwidth = 50
        axis.controller.config.input_mode = INPUT_MODE_POS_FILTER

    knee = axes[0]
    shoulder = axes[1]
    # knee.controller.input_mit_kp = kp["knee"]
    # knee.controller.input_mit_kd = kd["knee"]
    # shoulder.controller.input_mit_kp = kp["shoulder"]
    # shoulder.controller.input_mit_kd = kd["shoulder"]
    knee.controller.config.pos_gain = kp["knee"]
    knee.controller.config.vel_gain = kd["knee"]

    shoulder.controller.config.pos_gain = kp["shoulder"]
    shoulder.controller.config.vel_gain = kd["shoulder"]

    CF = 100 # HZ
    timestep = 1/CF
    start_time = time.time()

    # ---------------------------
    # Save CSV in Data Measurements folder
    # ---------------------------
    save_dir = "2 DOF PROTOTYPE/Data Measurements/Current Measurements"
    os.makedirs(save_dir, exist_ok=True)
    csv_path = os.path.join(save_dir, "sine_current_log.csv")

    print(f"Saving current data to: {csv_path}")

    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "knee_Iq", "shoulder_Iq", "knee_pos", "shoulder_pos"])

        while time.time() - start_time < duration:
            t = time.time() - start_time

            L1 = 0.13
            L2 = 0.13

            # ---- BOX PARAMETERS ----
            size = 0.012       # 4 cm box
            half = size / 2
            speed = 1       # box tracing speed (m/s)

            # ---- HOME IS YOUR CURRENT POINT ----
            home_x = -0.20
            home_z = -0.15

            # ---- TIME WITHIN SHAPE ----
            t_box = (t * speed) % 4.0  # 4 segments

            # ---- BOX PATH (clockwise) ----
            if t_box < 1.0:
                # Right
                x = home_x + half
                z = home_z - half
            elif t_box < 2.0:
                # Up
                x = home_x + half
                z = home_z + half
            elif t_box < 3.0:
                # Left
                x = home_x - half
                z = home_z + half
            else:
                # Down
                x = home_x - half
                z = home_z - half

            # ---- INVERSE KINEMATICS ----
            result = inverse_kinematics(x, z, L1, L2)

            shoulder_offset = 0.0
            knee_offset = 0.0

            if result:
                shoulder_pos, knee_pos = result
                shoulder_pos = shoulder_pos * (8 / (2 * math.pi)) + shoulder_offset
                knee_pos = knee_pos * (8 / (2 * math.pi)) + knee_offset
            else:
                print("Out of reach")
                continue

            # ---- SEND TO ODRIVE ----
            knee.controller.input_pos = knee_pos
            shoulder.controller.input_pos = shoulder_pos


            knee.controller.input_torque = ff_torque["knee"]
            shoulder.controller.input_torque = ff_torque["shoulder"]

            iq_knee = knee.motor.current_control.Iq_measured
            iq_shoulder = shoulder.motor.current_control.Iq_measured
            pos_knee = knee.encoder.pos_estimate
            pos_shoulder = shoulder.encoder.pos_estimate

            writer.writerow([t, iq_knee, iq_shoulder, pos_knee, pos_shoulder])

            time.sleep(timestep)

    # Stop torque at the end
    knee.controller.input_torque = 0
    shoulder.controller.input_torque = 0

    print("Sine wave movement complete!")
    print(f"Final positions: knee={pos_knee:.3f}, shoulder={pos_shoulder:.3f}")

# ---------------------------
# Jump sequence (example using sine for demo)
# ---------------------------
def jump():
    print("Starting sine wave movement for jump demo...")
    move_legs_sine(amplitude_knee=-1.0, amplitude_shoulder=1, freq=1, duration=10.0,
                   ff_torque={"knee":0, "shoulder":0}, kp={"knee":10,"shoulder":10}, kd={"knee":0.1,"shoulder":0.1})
    print("Jump demo complete!")

# Call the jump function
jump()


import math



