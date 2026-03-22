#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

csv_path = "2 DOF PROTOTYPE/Data Measurements/Current Measurements/sine_current_log.csv"
df = pd.read_csv(csv_path)

# Multiply position columns by (2π/8) = π/4
scale = 2 * np.pi / 8
torque_constant = 0.47
df["shoulder_pos"] = df["shoulder_pos"] * scale
df["knee_pos"] = df["knee_pos"] * scale
df["shoulder_torque"] = df["shoulder_Iq"] * torque_constant
df["knee_torque"] = df["knee_Iq"] * torque_constant

# Check columns
print(df.columns)

# Filter to first 10 seconds (your comment said first second but code uses 10)
df_first_second = df[df["time"] <= 10]

plt.figure(figsize=(8,5))
plt.plot(df_first_second["time"].to_numpy(), df_first_second["shoulder_Iq"].to_numpy(), label="Shoulder Actuator")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["knee_Iq"].to_numpy(), label="Knee Actuator")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["shoulder_pos"].to_numpy(), label="Shoulder Position [Radians]")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["knee_pos"].to_numpy(), label="Knee Position [Radians]")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["shoulder_torque"].to_numpy(), label="Shoulder Torque [Nm] ")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["knee_torque"].to_numpy(), label="Knee Torque [Nm]")

plt.xlabel("Time (s)")
plt.ylabel("Current / Position (scaled)")
plt.title("Currents and Scaled Positions during MIT Mode")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
