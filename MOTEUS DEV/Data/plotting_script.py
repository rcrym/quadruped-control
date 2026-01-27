import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

def plot_motor_data():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'motor_log_with_ruckig_3.csv')
    
    if not os.path.exists(csv_path):
        print(f"Error: Could not find {csv_path}")
        return

    # Load data
    df = pd.read_csv(csv_path)

    # --- DERIVED ACCELERATION MATH ---
    # Calculate time step (dt)
    # We use .diff() to find the time between samples
    dt = df['Time'].diff().fillna(df['Time'].iloc[1] - df['Time'].iloc[0] if len(df) > 1 else 0.01)
    
    # Calculate Actual Acceleration: a = dv / dt
    # We apply a rolling average window of 3 to smooth out encoder noise
    raw_accel = df['Actual_Vel'].diff() / dt
    df['Derived_Accel'] = raw_accel.rolling(window=3, center=True).mean()

    # Setup the 3-panel figure (Position, Velocity, Acceleration)
    fig, axes = plt.subplots(3, 1, figsize=(10, 12), sharex=True)
    ax_pos, ax_vel, ax_acc = axes
    fig.suptitle('Moteus Data - with Ruckig setting a constant jerk', fontsize=16, fontweight='bold')

    # 1. Position Tracking
    ax_pos.plot(df['Time'].values, df['Target_Pos'].values, 'r--', label='Ruckig Command', alpha=0.7)
    ax_pos.plot(df['Time'].values, df['Actual_Pos'].values, 'b-', label='Motor Actual', linewidth=1.5)
    ax_pos.set_ylabel('Position (rev)')
    ax_pos.set_title('Trajectory Tracking')

    # 2. Velocity Tracking
    ax_vel.plot(df['Time'].values, df['Target_Vel'].values, 'r--', label='Target', alpha=0.7)
    ax_vel.plot(df['Time'].values, df['Actual_Vel'].values, 'g-', label='Actual', linewidth=1.5)
    ax_vel.set_ylabel('Velocity (rev/s)')

    # 3. Acceleration: Command vs. Derived
    # This compares what Ruckig calculated vs what the motor actually did
    ax_acc.plot(df['Time'].values, df['Cmd_Accel'].values, 'm-', label='Command (Ruckig)', linewidth=2)
    ax_acc.plot(df['Time'].values, df['Derived_Accel'].values, 'c--', label='Derived (dv/dt)', alpha=0.8)
    ax_acc.set_ylabel('Accel (rev/s²)')
    ax_acc.set_xlabel('Time (seconds)')
    ax_acc.set_title('Acceleration Performance')

    # Formatting
    for ax in axes:
        ax.legend(loc='upper right')
        ax.grid(True, linestyle=':', alpha=0.6)

    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    print(f"Plotting {len(df)} data points...")
    plt.show()

if __name__ == "__main__":
    plot_motor_data()