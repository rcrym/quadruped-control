"""
pi_rl_control.py
----------------
Runs on the Raspberry Pi (dogpi).
Reads IMU + joint states, builds obs vector, sends to Mac for inference,
receives joint targets back, converts to actuator angles, sends to moteus.

Body frame convention: X=left, Y=back, Z=up  (baked into USD from OnShape)
  - Forward = negative Y command
  - Left    = positive X command

Joint order (alphabetical, matches IsaacLab sim):
  Index:  0        1        2           3        4        5
  Joint:  FL_hip   FL_knee  FL_shoulder FR_hip   FR_knee  FR_shoulder
  Index:  6        7        8           9        10       11
  Joint:  RL_hip   RL_knee  RL_shoulder RR_hip   RR_knee  RR_shoulder

Motor IDs (from RL_LEGS_CONFIG):
  FL: hip=1  shoulder=2  knee=3
  FR: hip=4  shoulder=5  knee=6
  RR: hip=7  shoulder=8  knee=9
  RL: hip=10 shoulder=11 knee=12

Knee offset convention:
  Left  knees (FL, RL): actuator = sim + 57.37 deg
  Right knees (FR, RR): actuator = sim - 57.37 deg
  (all hips and shoulders: actuator = sim, no offset)
"""

import asyncio
import math
import socket
import time

import moteus_pi3hat
import numpy as np
from scipy.spatial.transform import Rotation

# --------------------------------------------------------------------------
# Import your existing robot infrastructure
# --------------------------------------------------------------------------
from robot.low_level_control.create_controllers import create_controllers
from robot.low_level_control.create_transport import create_transport
from robot.low_level_control.utils.async_stop_all_motors import async_stop_all_motors
from robot.low_level_control.imu import (
    apply_imu_rotation_correction,
    apply_imu_rotation_correction_dps_to_rad_s,
    cycle_commands_and_update_IMU,
    get_imu_data,
)
from robot.high_level_control.utils.math import radians_to_turns, clamp
from robot.config import (
    ACCEL_LIMIT,
    VEL_LIMIT,
    MAX_TORQUE,
    WATCHDOG_TIMEOUT,
    CONTROL_LOOP_HZ_RL,
)

# --------------------------------------------------------------------------
# Constants
# --------------------------------------------------------------------------
KNEE_OFFSET_RAD = math.radians(57.37)

# Mac address for policy inference server
MAC_IP   = "192.168.1.X"   # <-- set this to your Mac's IP
MAC_PORT = 5005

# Observation vector size (base_lin_vel removed → 45 dims)
OBS_DIM  = 45
# Action vector size
ACT_DIM  = 12

# Control loop timing
DT = 1.0 / CONTROL_LOOP_HZ_RL   # 0.02s at 50Hz

# How long to spend interpolating to nominal pose before handing off to policy
INTERP_DURATION_S = 3.0

# --------------------------------------------------------------------------
# Default joint positions in SIM frame (nominal standing pose)
# Alphabetical order: FL_hip, FL_knee, FL_shoulder, FR_hip, FR_knee,
#                     FR_shoulder, RL_hip, RL_knee, RL_shoulder,
#                     RR_hip, RR_knee, RR_shoulder
# --------------------------------------------------------------------------
DEFAULT_JOINT_POS_SIM = np.array([
    math.radians(-30.0),   # FL_hip
    math.radians(0.0),     # FL_knee  (57.37 - 57.37 = 0 in sim)
    math.radians(-135.0),  # FL_shoulder
    math.radians(30.0),    # FR_hip
    math.radians(0.0),     # FR_knee  (-57.37 + 57.37 = 0 in sim)
    math.radians(135.0),   # FR_shoulder
    math.radians(30.0),    # RL_hip
    math.radians(0.0),     # RL_knee  (57.37 - 57.37 = 0 in sim)
    math.radians(-135.0),  # RL_shoulder
    math.radians(-30.0),   # RR_hip
    math.radians(0.0),     # RR_knee  (-57.37 + 57.37 = 0 in sim)
    math.radians(135.0),   # RR_shoulder
], dtype=np.float64)

# --------------------------------------------------------------------------
# Motor ID mapping — one entry per sim joint index (alphabetical)
# --------------------------------------------------------------------------
# Sim index → (motor_id, joint_type)
# joint_type: 'hip', 'knee_left', 'knee_right', 'shoulder'
JOINT_MOTOR_MAP = [
    (1,  'hip'),          # 0: FL_hip
    (3,  'knee_left'),    # 1: FL_knee
    (2,  'shoulder'),     # 2: FL_shoulder
    (4,  'hip'),          # 3: FR_hip
    (6,  'knee_right'),   # 4: FR_knee
    (5,  'shoulder'),     # 5: FR_shoulder
    (10, 'hip'),          # 6: RL_hip
    (12, 'knee_left'),    # 7: RL_knee
    (11, 'shoulder'),     # 8: RL_shoulder
    (7,  'hip'),          # 9: RR_hip
    (9,  'knee_right'),   # 10: RR_knee
    (8,  'shoulder'),     # 11: RR_shoulder
]

# Joint limits in ACTUATOR/MOTEUS frame (from RL_LEGS_CONFIG)
# Same order as JOINT_MOTOR_MAP
JOINT_LIMITS_ACTUATOR = [
    (math.radians(-60), 0),              # 0: FL_hip
    (0, math.radians(105)),              # 1: FL_knee (actuator frame)
    (math.radians(-180), 0),             # 2: FL_shoulder
    (0, math.radians(60)),               # 3: FR_hip
    (-math.radians(105), 0),             # 4: FR_knee (actuator frame)
    (0, math.radians(180)),              # 5: FR_shoulder
    (0, math.radians(60)),               # 6: RL_hip
    (0, math.radians(105)),              # 7: RL_knee (actuator frame)
    (math.radians(-180), 0),             # 8: RL_shoulder
    (math.radians(-60), 0),              # 9: RR_hip
    (-math.radians(105), 0),             # 10: RR_knee (actuator frame)
    (0, math.radians(180)),              # 11: RR_shoulder
]

# --------------------------------------------------------------------------
# Coordinate conversions
# --------------------------------------------------------------------------

def sim_to_actuator(sim_angle_rad: float, joint_type: str) -> float:
    """Convert sim-frame joint angle to actuator/moteus angle."""
    if joint_type == 'knee_left':
        return sim_angle_rad + KNEE_OFFSET_RAD
    elif joint_type == 'knee_right':
        return sim_angle_rad - KNEE_OFFSET_RAD
    else:
        return sim_angle_rad  # hip and shoulder: no conversion


def actuator_to_sim(actuator_angle_rad: float, joint_type: str) -> float:
    """Convert actuator/moteus angle to sim-frame joint angle."""
    if joint_type == 'knee_left':
        return actuator_angle_rad - KNEE_OFFSET_RAD
    elif joint_type == 'knee_right':
        return actuator_angle_rad + KNEE_OFFSET_RAD
    else:
        return actuator_angle_rad  # hip and shoulder: no conversion


# --------------------------------------------------------------------------
# Default joint positions in ACTUATOR frame (for sending to moteus)
# --------------------------------------------------------------------------
DEFAULT_JOINT_POS_ACTUATOR = np.array([
    sim_to_actuator(DEFAULT_JOINT_POS_SIM[i], JOINT_MOTOR_MAP[i][1])
    for i in range(ACT_DIM)
], dtype=np.float64)


# --------------------------------------------------------------------------
# IMU helpers
# --------------------------------------------------------------------------

def projected_gravity_from_corrected_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Project gravity vector [0, 0, -1] into body frame using corrected Euler angles.
    Uses ZYX convention (yaw, pitch, roll).
    roll, pitch, yaw: corrected angles in radians (output of apply_imu_rotation_correction)
    Body frame: X=left, Y=back, Z=up
    """
    r = Rotation.from_euler('XYZ', [roll, pitch, yaw]) 
    gravity_world = np.array([0.0, 0.0, -1.0])
    return r.inv().apply(gravity_world)


# --------------------------------------------------------------------------
# Build observation vector (45 dims, no base_lin_vel)
# --------------------------------------------------------------------------

def build_obs(
    base_ang_vel_rad_s: np.ndarray,   # (3,) body frame rad/s
    proj_gravity: np.ndarray,          # (3,) body frame
    vel_command: np.ndarray,           # (3,) [vx, vy, yaw]
    joint_pos_sim: np.ndarray,         # (12,) in sim frame, alphabetical
    joint_vel_sim: np.ndarray,         # (12,) in sim frame rad/s, alphabetical
    last_action: np.ndarray,           # (12,) previous policy output
) -> np.ndarray:
    """
    Build 45-dim observation vector matching IsaacLab policy input.
    base_lin_vel has been removed from observations.
    """
    joint_pos_rel = joint_pos_sim - DEFAULT_JOINT_POS_SIM

    obs = np.concatenate([
        base_ang_vel_rad_s,   # 3
        proj_gravity,          # 3
        vel_command,           # 3
        joint_pos_rel,         # 12
        joint_vel_sim,         # 12
        last_action,           # 12
    ]).astype(np.float32)

    assert obs.shape == (OBS_DIM,), f"Expected obs dim {OBS_DIM}, got {obs.shape}"
    return obs


# --------------------------------------------------------------------------
# Read joint states from moteus result
# Returns (joint_pos_sim, joint_vel_sim) both in alphabetical sim-frame order
# --------------------------------------------------------------------------

def parse_moteus_results(results: dict) -> tuple[np.ndarray, np.ndarray]:
    """
    Parse moteus cycle results into sim-frame joint arrays.
    results: dict mapping motor_id -> moteus result object
    Returns:
        joint_pos_sim: (12,) rad in sim frame
        joint_vel_sim: (12,) rad/s in sim frame
    """
    joint_pos_sim = np.zeros(ACT_DIM, dtype=np.float64)
    joint_vel_sim = np.zeros(ACT_DIM, dtype=np.float64)

    for sim_idx, (motor_id, joint_type) in enumerate(JOINT_MOTOR_MAP):
        result = results.get(motor_id)
        if result is None:
            # Use default if no result (shouldn't happen in normal operation)
            joint_pos_sim[sim_idx] = DEFAULT_JOINT_POS_SIM[sim_idx]
            joint_vel_sim[sim_idx] = 0.0
            continue

        # Moteus returns position in motor-side turns, convert to joint radians
        # accounting for 8:1 gear ratio: joint_rad = turns * 2π / gear_ratio
        pos_turns   = result.values[moteus_pi3hat.Register.POSITION]
        vel_turns_s = result.values[moteus_pi3hat.Register.VELOCITY]

        from robot.constants import GEAR_RATIO
        actuator_rad = pos_turns * (2.0 * math.pi / GEAR_RATIO)
        actuator_vel = vel_turns_s * (2.0 * math.pi / GEAR_RATIO)

        # Convert actuator → sim frame
        joint_pos_sim[sim_idx] = actuator_to_sim(actuator_rad, joint_type)
        joint_vel_sim[sim_idx] = actuator_vel  # velocity sign same as position

    return joint_pos_sim, joint_vel_sim


# --------------------------------------------------------------------------
# Build moteus commands from policy action output
# --------------------------------------------------------------------------

def build_moteus_commands(
    controllers: dict,
    action: np.ndarray,       # (12,) raw policy output
    action_scale: float = 0.4,
) -> list:
    """
    Convert policy action to moteus position commands.
    action: raw network output (before scaling)
    action_scale: matches sim config (0.4)
    """
    # Compute target joint positions in sim frame
    target_sim = DEFAULT_JOINT_POS_SIM + action * action_scale

    commands = []
    for sim_idx, (motor_id, joint_type) in enumerate(JOINT_MOTOR_MAP):
        # Convert to actuator frame
        target_actuator = sim_to_actuator(target_sim[sim_idx], joint_type)

        # Clamp to joint limits
        lo, hi = JOINT_LIMITS_ACTUATOR[sim_idx]
        target_actuator_clamped = clamp(target_actuator, lo, hi)

        # Convert radians to turns for moteus (accounts for 8:1 gear ratio)
        target_turns = radians_to_turns(target_actuator_clamped)

        commands.append(
            controllers[motor_id].make_position(
                position=target_turns,
                velocity=math.nan,
                accel_limit=ACCEL_LIMIT,
                velocity_limit=VEL_LIMIT,
                maximum_torque=MAX_TORQUE,
                watchdog_timeout=WATCHDOG_TIMEOUT,
            )
        )

    return commands


# --------------------------------------------------------------------------
# Interpolate to nominal pose
# --------------------------------------------------------------------------

async def interpolate_to_nominal(
    controllers: dict,
    transport,
    current_actuator_pos: np.ndarray,  # (12,) current actuator angles in rad
    duration_s: float = INTERP_DURATION_S,
) -> None:
    """
    Smoothly move all joints from current position to nominal standing pose.
    """
    print(f"Interpolating to nominal pose over {duration_s:.1f}s...")

    n_steps = int(duration_s * CONTROL_LOOP_HZ_RL)
    for step in range(n_steps + 1):
        alpha = step / n_steps
        target = (1.0 - alpha) * current_actuator_pos + alpha * DEFAULT_JOINT_POS_ACTUATOR

        commands = []
        for sim_idx, (motor_id, joint_type) in enumerate(JOINT_MOTOR_MAP):
            lo, hi = JOINT_LIMITS_ACTUATOR[sim_idx]
            target_clamped = clamp(target[sim_idx], lo, hi)
            target_turns = radians_to_turns(target_clamped)  # accounts for 8:1 gear ratio

            commands.append(
                controllers[motor_id].make_position(
                    position=target_turns,
                    velocity=math.nan,
                    accel_limit=ACCEL_LIMIT,
                    velocity_limit=VEL_LIMIT,
                    maximum_torque=MAX_TORQUE,
                    watchdog_timeout=WATCHDOG_TIMEOUT,
                )
            )

        await transport.cycle(commands, request_attitude=False)
        await asyncio.sleep(DT)

    print("Nominal pose reached.")


# --------------------------------------------------------------------------
# Main control loop
# --------------------------------------------------------------------------

async def main():
    transport    = create_transport()
    controllers  = create_controllers(transport)

    await async_stop_all_motors(controllers, transport)
    await asyncio.sleep(0.2)

    # ---- Socket setup ----
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.005)   # 5ms timeout — half of 10ms budget
    mac_addr = (MAC_IP, MAC_PORT)

    # ---- Wait for initial IMU reading ----
    last_imu_result = None
    print("Waiting for initial IMU reading...")
    while last_imu_result is None:
        last_imu_result = await get_imu_data(transport, last_imu_result)
    print("Got initial IMU reading.")

    # ---- Read current joint positions ----
    print("Reading current joint positions...")
    query_commands = [
        controllers[motor_id].make_query()
        for motor_id, _ in JOINT_MOTOR_MAP
    ]
    results_raw = await transport.cycle(query_commands, request_attitude=False)
    results = {r.id: r for r in results_raw if r is not None}
    current_joint_pos_sim, _ = parse_moteus_results(results)
    current_actuator_pos = np.array([
        sim_to_actuator(current_joint_pos_sim[i], JOINT_MOTOR_MAP[i][1])
        for i in range(ACT_DIM)
    ])

    # ---- Interpolate to nominal ----
    await interpolate_to_nominal(controllers, transport, current_actuator_pos)

    # ---- Policy rollout ----
    last_action = np.zeros(ACT_DIM, dtype=np.float32)
    # last_targets_sim tracks the last commanded sim-frame targets for fallback
    last_targets_sim = DEFAULT_JOINT_POS_SIM.copy()

    # Velocity command — updated by joystick/keyboard
    # NOTE: body frame X=left, Y=back
    # Forward = negative Y, Left = positive X
    vel_command = np.zeros(3, dtype=np.float32)   # [vx, vy, yaw]

    print("Starting RL policy control loop at 50Hz...")
    next_time = time.monotonic()

    try:
        while True:
            next_time += DT

            # ---- Read IMU ----
            if last_imu_result is None:
                # Shouldn't happen after init but guard anyway
                last_imu_result = await get_imu_data(transport, last_imu_result)
                if last_imu_result is None:
                    await asyncio.sleep(DT)
                    continue

            euler_rad = last_imu_result.euler_rad
            rates     = last_imu_result.rate_dps

            # Apply mounting rotation correction
            # Returns [roll, pitch, yaw] in body frame (X=left, Y=back, Z=up)
            corrected_euler = apply_imu_rotation_correction(
                euler_rad.roll, euler_rad.pitch, euler_rad.yaw
            )

            # Angular velocity in body frame rad/s
            omega_rad_s = apply_imu_rotation_correction_dps_to_rad_s(
                rates.x, rates.y, rates.z
            )
            base_ang_vel = np.array(omega_rad_s, dtype=np.float32)

            # Projected gravity from corrected Euler angles
            proj_grav = projected_gravity_from_corrected_euler(
                corrected_euler[0], corrected_euler[1], corrected_euler[2]
            ).astype(np.float32)

            # ---- Read joint states ----
            # We'll get these from the previous cycle result
            # (moteus returns state from previous command)
            joint_pos_sim, joint_vel_sim = parse_moteus_results(results)

            # ---- Build observation ----
            obs = build_obs(
                base_ang_vel_rad_s = base_ang_vel,
                proj_gravity       = proj_grav,
                vel_command        = vel_command,
                joint_pos_sim      = joint_pos_sim,
                joint_vel_sim      = joint_vel_sim,
                last_action        = last_action,
            )

            # ---- Send obs to Mac, receive action ----
            sock.sendto(obs.tobytes(), mac_addr)

            try:
                data, _ = sock.recvfrom(ACT_DIM * 4)
                action = np.frombuffer(data, dtype=np.float32).copy()
                last_action = action
                # Update last known sim targets for fallback
                last_targets_sim = DEFAULT_JOINT_POS_SIM + action * 0.4
            except socket.timeout:
                print("UDP timeout — holding last targets")
                # Recompute action that would reproduce last_targets_sim
                action = last_action  # keep sending same action to moteus

            # ---- Build and send moteus commands ----
            commands = build_moteus_commands(controllers, action, action_scale=0.4)

            # Cycle commands and get new IMU + joint state for next iteration
            last_imu_result = await cycle_commands_and_update_IMU(
                last_imu_result, commands, transport
            )

            # Parse results for next cycle
            results_raw = await transport.cycle([], request_attitude=False)
            # Note: cycle_commands_and_update_IMU already sent commands.
            # The results come back from that same cycle — you may need to
            # adjust this depending on how cycle_commands_and_update_IMU
            # returns results in your implementation.
            # If it returns results, use those. Otherwise query next iteration.
            results = {r.id: r for r in (results_raw or []) if r is not None}

            # ---- Timing ----
            sleep_time = next_time - time.monotonic()
            if sleep_time > 0:
                await asyncio.sleep(sleep_time)
            else:
                print(f"Loop overrun by {-sleep_time*1000:.1f}ms")

    except KeyboardInterrupt:
        print("\nStopping — returning to nominal pose...")
        await interpolate_to_nominal(controllers, transport, current_actuator_pos)
        await asyncio.sleep(0.5)
    finally:
        print("Stopping motors.")
        await transport.cycle(
            [controllers[mid].make_stop() for mid, _ in JOINT_MOTOR_MAP]
        )
        sock.close()
        print("Done.")


if __name__ == "__main__":
    asyncio.run(main())