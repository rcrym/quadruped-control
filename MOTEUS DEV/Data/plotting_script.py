import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

def plot_motor_data():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, 'motor_log.csv')
    
    if not os.path.exists(csv_path):
        print(f"Error: Could not find {csv_path}")
        return

    # Load data
    df = pd.read_csv(csv_path)

    # --- DERIVED KINEMATICS MATH ---
    # 1. Calculate time step (dt)
    df['dt'] = df['Time'].diff().fillna(method='bfill')
    
    # 2. Derive Velocity: v = dp / dt
    # We use a window to smooth position noise before/during differentiation
    vel_window = 15 
    raw_derived_vel = df['Actual_Pos'].diff() / df['dt']
    df['Derived_Vel'] = raw_derived_vel.rolling(window=vel_window, center=True).mean()

    # 3. Derive Acceleration: a = dv / dt
    # Acceleration needs a larger window because it amplifies noise twice
    accel_window = 15
    raw_derived_accel = df['Derived_Vel'].diff() / df['dt']
    df['Derived_Accel'] = raw_derived_accel.rolling(window=accel_window, center=True).mean()

    # Setup the 3-panel figure
    fig, axes = plt.subplots(3, 1, figsize=(10, 12), sharex=True)
    ax_pos, ax_vel, ax_acc = axes
    fig.suptitle('Moteus Data - Fully Derived Kinematics', fontsize=16, fontweight='bold')

    # 1. Position Tracking
    ax_pos.plot(df['Time'], df['Target_Pos'], 'r--', label='Ruckig Target', alpha=0.7)
    ax_pos.plot(df['Time'], df['Actual_Pos'], 'b-', label='Motor Actual', linewidth=1.5)
    ax_pos.set_ylabel('Position (rev)')
    ax_pos.set_title('Position')

    # 2. Velocity: Target vs Register vs Derived
    ax_vel.plot(df['Time'], df['Target_Vel'], 'r--', label='Ruckig Target', alpha=0.7)
    ax_vel.plot(df['Time'], df['Actual_Vel'], 'g-', label='Register Vel (Motor)', alpha=0.5)
    ax_vel.plot(df['Time'], df['Derived_Vel'], 'k-', label=f'Derived Vel (win={vel_window})', linewidth=1)
    ax_vel.set_ylabel('Velocity (rev/s)')
    ax_vel.set_title('Velocity Comparison')

    # 3. Acceleration: Command vs. Derived
    ax_acc.plot(df['Time'], df['Cmd_Accel'], 'm-', label='Command (Ruckig)', linewidth=2)
    ax_acc.plot(df['Time'], df['Derived_Accel'], 'c-', label=f'Derived Accel (win={accel_window})', alpha=0.8)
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