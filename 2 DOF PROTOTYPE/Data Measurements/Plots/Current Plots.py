#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt

csv_path = "2 DOF PROTOTYPE/Data Measurements/Current Measurements/current_log.csv"
df = pd.read_csv(csv_path)

# Check columns
print(df.columns)

# Filter to first second
df_first_second = df[df["time"] <= 1.0]

plt.figure(figsize=(8,5))
plt.plot(df_first_second["time"].to_numpy(), df_first_second["axis0_odrive1_Iq"].to_numpy(), label="Shoulder Actuator")
plt.plot(df_first_second["time"].to_numpy(), df_first_second["axis0_odrive2_Iq"].to_numpy(), label="Knee Actuator")

plt.xlabel("Time (s)")
plt.ylabel("Current (A)")
plt.title("Currents during MIT Mode")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
