"""
pi_rl_control.py
----------------
Runs on the Raspberry Pi (dogpi).

Body frame convention (baked into USD from OnShape):
  +X = LEFT
  +Y = BACK  (forward = negative Y)
  +Z = UP

Joint order (alphabetical, matches IsaacLab sim):
  Index:  0        1        2           3        4        5
  Joint:  FL_hip   FL_knee  FL_shoulder FR_hip   FR_knee  FR_shoulder
  Index:  6        7        8           9        10       11
  Joint:  RL_hip   RL_knee  RL_shoulder RR_hip   RR_knee  RR_shoulder

Motor IDs:
  FL: hip=1  shoulder=2  knee=3
  FR: hip=4  shoulder=5  knee=6
  RR: hip=7  shoulder=8  knee=9
  RL: hip=10 shoulder=11 knee=12

Knee offset (sim to/from actuator):
  Left  knees (FL idx=1, RL idx=7):  actuator = sim + 57.37deg
  Right knees (FR idx=4, RR idx=10): actuator = sim - 57.37deg
  Hips and shoulders: actuator = sim (no offset)

Observation vector (45 dims, base_lin_vel REMOVED):
  [0:3]   base_ang_vel   (rad/s, body frame X=left Y=back Z=up)
  [3:6]   projected_gravity (body frame)
  [6:9]   velocity_commands [vx, vy, yaw_rate]
  [9:21]  joint_pos_rel  (sim frame rad, relative to default)
  [21:33] joint_vel      (sim frame rad/s)
  [33:45] last_action    (raw policy output)

Gamepad axes (body frame +X=left +Y=back):
  left stick X  → vx  (positive = left)
  left stick Y  → vy  (stick forward = negative axis = negative vy = forward)
  right stick X → yaw (right stick left = positive = CCW)
"""

import asyncio
import math
import socket
import time
from math import radians

import numpy as np
import pygame
from scipy.spatial.transform import Rotation

# Hardware imports — only available on Pi with moteus/pi3hat
# Set SIMULATED_MODE = True on Mac/dev machine to skip these
try:
    import moteus_pi3hat
    from robot.low_level_control.create_controllers import create_controllers
    from robot.low_level_control.create_transport import create_transport
    from robot.low_level_control.utils.async_stop_all_motors import async_stop_all_motors
    from robot.low_level_control.imu import (
        apply_imu_rotation_correction,
        apply_imu_rotation_correction_dps_to_rad_s,
        cycle_commands_and_update_IMU,
        get_imu_data,
    )
    HARDWARE_AVAILABLE = True
except ImportError:
    HARDWARE_AVAILABLE = False
    print("WARNING: Hardware imports failed — forcing SIMULATED_MODE=True")

# --------------------------------------------------------------------------
# Configuration — edit these before running
# --------------------------------------------------------------------------
MAC_IP            = "192.168.1.224"   # <-- set to Mac IP on robot network
MAC_PORT          = 5005

# control_hz = 1 / (decimation × sim_dt)                                                                                                                     
                                                                                                                                                             
#   Config:

decimation = 4
sim_dt     = 0.005 # s
CONTROL_LOOP_HZ   = 50              # sim physics dt is 0.005 and decimation was 4 so 50 Hz matches sim control frequency
INTERP_DURATION_S = 3.0
ACTION_SCALE      = 0.25             # must match sim config scale=

SIMULATED_MODE    = False           # True = no moteus, prints debug only

# Gamepad velocity limits (body frame)
VX_MAX  = 0.5    # m/s lateral   (+X = left)
VY_MAX  = 0.5    # m/s forward/back  (forward = negative vy)
YAW_MAX = 0.5    # rad/s

# --------------------------------------------------------------------------
# Constants
# --------------------------------------------------------------------------
KNEE_OFFSET_RAD = radians(57.37)
GEAR_RATIO      = 8.0
OBS_DIM         = 45   # base_lin_vel removed
ACT_DIM         = 12
DT              = 1.0 / CONTROL_LOOP_HZ
LOG_EVERY_N = 10  # → 5 Hz


# --------------------------------------------------------------------------
# Default joint positions — SIM frame (nominal standing pose)
# Alphabetical order:
#   FL_hip, FL_knee, FL_shoulder, FR_hip, FR_knee, FR_shoulder,
#   RL_hip, RL_knee, RL_shoulder, RR_hip, RR_knee, RR_shoulder
#
# Knee sim = 0 because:
#   Left  knees: actuator= 57.37deg → sim = actuator - 57.37 = 0
#   Right knees: actuator=-57.37deg → sim = actuator + 57.37 = 0
# --------------------------------------------------------------------------
# DEFAULT_JOINT_POS_SIM = np.array([
#     radians(-30.0),    # 0:  FL_hip
#     radians(0.0),      # 1:  FL_knee
#     radians(-135.0),   # 2:  FL_shoulder
#     radians(30.0),     # 3:  FR_hip
#     radians(0.0),      # 4:  FR_knee
#     radians(135.0),    # 5:  FR_shoulder
#     radians(30.0),     # 6:  RL_hip
#     radians(0.0),      # 7:  RL_knee
#     radians(-135.0),   # 8:  RL_shoulder
#     radians(-30.0),    # 9:  RR_hip
#     radians(0.0),      # 10: RR_knee
#     radians(135.0),    # 11: RR_shoulder
# ], dtype=np.float64)

DEFAULT_JOINT_POS_SIM = np.array([
    radians(-30.0),    # 0:  FL_hip
    radians(0.0),      # 1:  FL_knee
    radians(-135.0),   # 2:  FL_shoulder
    radians(30.0),     # 3:  FR_hip
    radians(0.0),      # 4:  FR_knee
    radians(135.0),    # 5:  FR_shoulder
    radians(30.0),     # 6:  RL_hip
    radians(0.0),      # 7:  RL_knee
    radians(-135.0),   # 8:  RL_shoulder
    radians(-30.0),    # 9:  RR_hip
    radians(0.0),      # 10: RR_knee
    radians(135.0),    # 11: RR_shoulder
], dtype=np.float64)

# --------------------------------------------------------------------------
# Motor map: sim_idx → (motor_id, joint_type)
# joint_type: 'hip' | 'shoulder' | 'knee_left' | 'knee_right'
# --------------------------------------------------------------------------
JOINT_MOTOR_MAP = [
    (1,  'hip'),          # sim 0:  FL_hip
    (3,  'knee_left'),    # sim 1:  FL_knee   (actuator = sim + 57.37)
    (2,  'shoulder'),     # sim 2:  FL_shoulder
    (4,  'hip'),          # sim 3:  FR_hip
    (6,  'knee_right'),   # sim 4:  FR_knee   (actuator = sim - 57.37)
    (5,  'shoulder'),     # sim 5:  FR_shoulder
    (10, 'hip'),          # sim 6:  RL_hip
    (12, 'knee_left'),    # sim 7:  RL_knee   (actuator = sim + 57.37)
    (11, 'shoulder'),     # sim 8:  RL_shoulder
    (7,  'hip'),          # sim 9:  RR_hip
    (9,  'knee_right'),   # sim 10: RR_knee   (actuator = sim - 57.37)
    (8,  'shoulder'),     # sim 11: RR_shoulder
]

JOINT_NAMES = [
    "FL_hip", "FL_knee", "FL_shoulder",
    "FR_hip", "FR_knee", "FR_shoulder",
    "RL_hip", "RL_knee", "RL_shoulder",
    "RR_hip", "RR_knee", "RR_shoulder",
]

# Joint limits in ACTUATOR frame (radians)
JOINT_LIMITS_ACTUATOR = [
    (radians(-60),  radians(0)),    # 0:  FL_hip
    (radians(0),    radians(105)),  # 1:  FL_knee  (actuator frame)
    (radians(-180), radians(0)),    # 2:  FL_shoulder
    (radians(0),    radians(60)),   # 3:  FR_hip
    (radians(-105), radians(0)),    # 4:  FR_knee  (actuator frame)
    (radians(0),    radians(180)),  # 5:  FR_shoulder
    (radians(0),    radians(60)),   # 6:  RL_hip
    (radians(0),    radians(105)),  # 7:  RL_knee  (actuator frame)
    (radians(-180), radians(0)),    # 8:  RL_shoulder
    (radians(-60),  radians(0)),    # 9:  RR_hip
    (radians(-105), radians(0)),    # 10: RR_knee  (actuator frame)
    (radians(0),    radians(180)),  # 11: RR_shoulder
]

# --------------------------------------------------------------------------
# Math utilities
# --------------------------------------------------------------------------

def clamp(value: float, lo: float, hi: float) -> float:
    lo, hi = min(lo, hi), max(lo, hi)
    return max(lo, min(value, hi))


def radians_to_turns(rad: float) -> float:
    """Joint radians → motor-side turns (8:1 gear ratio)."""
    return rad * (GEAR_RATIO / (2.0 * math.pi))


def turns_to_rad(turns: float) -> float:
    """Motor-side turns → joint radians (8:1 gear ratio)."""
    return turns * (2.0 * math.pi / GEAR_RATIO)


# --------------------------------------------------------------------------
# Sim ↔ actuator angle conversions
# --------------------------------------------------------------------------

def sim_to_actuator(sim_rad: float, joint_type: str) -> float:
    if joint_type == 'knee_left':
        return sim_rad + KNEE_OFFSET_RAD
    elif joint_type == 'knee_right':
        return sim_rad - KNEE_OFFSET_RAD
    return sim_rad


def actuator_to_sim(actuator_rad: float, joint_type: str) -> float:
    if joint_type == 'knee_left':
        return actuator_rad - KNEE_OFFSET_RAD
    elif joint_type == 'knee_right':
        return actuator_rad + KNEE_OFFSET_RAD
    return actuator_rad


# Nominal actuator positions (precomputed once at module load)
DEFAULT_JOINT_POS_ACTUATOR = np.array([
    sim_to_actuator(DEFAULT_JOINT_POS_SIM[i], JOINT_MOTOR_MAP[i][1])
    for i in range(ACT_DIM)
], dtype=np.float64)


# --------------------------------------------------------------------------
# IMU: projected gravity from corrected Euler angles
# --------------------------------------------------------------------------

def projected_gravity_from_corrected_euler(
    roll: float, pitch: float, yaw: float
) -> np.ndarray:
    """
    Project gravity [0, 0, -1] (world Z-up) into body frame.
    roll/pitch/yaw are the OUTPUT of apply_imu_rotation_correction,
    already corrected to body frame (X=left, Y=back, Z=up).
    Uses intrinsic XYZ rotation order.
    """
    r = Rotation.from_euler('XYZ', [roll, pitch, yaw])
    gravity_world = np.array([0.0, 0.0, -1.0])
    return r.inv().apply(gravity_world)


# --------------------------------------------------------------------------
# Build observation vector (45 dims, base_lin_vel removed)
# --------------------------------------------------------------------------

def build_obs(
    base_ang_vel:  np.ndarray,  # (3,) rad/s body frame
    proj_gravity:  np.ndarray,  # (3,) body frame
    vel_command:   np.ndarray,  # (3,) [vx, vy, yaw_rate]
    joint_pos_sim: np.ndarray,  # (12,) sim frame rad, alphabetical
    joint_vel_sim: np.ndarray,  # (12,) sim frame rad/s
    last_action:   np.ndarray,  # (12,) previous raw policy output
) -> np.ndarray:
    """
    [0:3]   base_ang_vel
    [3:6]   projected_gravity
    [6:9]   velocity_commands
    [9:21]  joint_pos_rel  (relative to default)
    [21:33] joint_vel
    [33:45] last_action
    """
    joint_pos_rel = joint_pos_sim - DEFAULT_JOINT_POS_SIM
    obs = np.concatenate([
        base_ang_vel,
        proj_gravity,
        vel_command,
        joint_pos_rel,
        joint_vel_sim,
        last_action,
    ]).astype(np.float32)
    assert obs.shape == (OBS_DIM,), f"Obs shape {obs.shape} != ({OBS_DIM},)"
    return obs


# --------------------------------------------------------------------------
# Parse moteus results → sim-frame arrays
# --------------------------------------------------------------------------

def parse_moteus_results(results: dict) -> tuple:
    """
    Convert moteus results to sim-frame joint positions and velocities.

    Moteus reports motor-side turns:
      actuator_rad = turns_to_rad(turns)          [gear ratio: /8]
      sim_rad      = actuator_to_sim(actuator_rad) [knee offset]

    Velocity: same gear ratio conversion, knee offset is constant so
    no additional term for velocity.
    """
    joint_pos_sim = np.zeros(ACT_DIM, dtype=np.float64)
    joint_vel_sim = np.zeros(ACT_DIM, dtype=np.float64)

    for sim_idx, (motor_id, joint_type) in enumerate(JOINT_MOTOR_MAP):
        result = results.get(motor_id)
        if result is None:
            joint_pos_sim[sim_idx] = DEFAULT_JOINT_POS_SIM[sim_idx]
            joint_vel_sim[sim_idx] = 0.0
            continue

        pos_turns   = result.values[moteus_pi3hat.Register.POSITION]
        vel_turns_s = result.values[moteus_pi3hat.Register.VELOCITY]

        # Step 1: motor-side turns → joint radians (divide by gear ratio)
        actuator_rad = turns_to_rad(pos_turns)
        actuator_vel = turns_to_rad(vel_turns_s)

        # Step 2: actuator frame → sim frame (knee offset only, no sign flip)
        joint_pos_sim[sim_idx] = actuator_to_sim(actuator_rad, joint_type)
        joint_vel_sim[sim_idx] = actuator_vel

    return joint_pos_sim, joint_vel_sim


# --------------------------------------------------------------------------
# Build moteus commands from policy action
# --------------------------------------------------------------------------

def build_moteus_commands(controllers: dict, action: np.ndarray) -> list:
    """
    target_sim = default_sim + action * ACTION_SCALE
    sim → actuator (knee offset) → clamp → turns (gear ratio) → moteus
    """
    target_sim = DEFAULT_JOINT_POS_SIM + action.astype(np.float64) * ACTION_SCALE
    commands = []
    for sim_idx, (motor_id, joint_type) in enumerate(JOINT_MOTOR_MAP):
        target_act     = sim_to_actuator(target_sim[sim_idx], joint_type)
        lo, hi         = JOINT_LIMITS_ACTUATOR[sim_idx]
        target_act     = clamp(target_act, lo, hi)
        target_turns   = radians_to_turns(target_act)
        commands.append(controllers[motor_id].make_position(
            position=target_turns,
            velocity=math.nan,
            accel_limit=math.nan, # was not capped in sim
            # velocity_limit=30.0,
            velocity_limit=44.0, # to match sim max speed from spec. 
            maximum_torque=11.0,
            watchdog_timeout=0.5,
        ))
    return commands


# --------------------------------------------------------------------------
# Interpolate to nominal pose
# --------------------------------------------------------------------------

async def interpolate_to_nominal(
    controllers, transport,
    current_actuator_pos: np.ndarray,
    duration_s: float = INTERP_DURATION_S,
) -> None:
    print(f"Interpolating to nominal over {duration_s:.1f}s...")
    n_steps = int(duration_s * CONTROL_LOOP_HZ)
    for step in range(n_steps + 1):
        alpha  = step / n_steps
        target = (1.0 - alpha) * current_actuator_pos + alpha * DEFAULT_JOINT_POS_ACTUATOR
        cmds = []
        for sim_idx, (motor_id, _) in enumerate(JOINT_MOTOR_MAP):
            lo, hi = JOINT_LIMITS_ACTUATOR[sim_idx]
            cmds.append(controllers[motor_id].make_position(
                position=radians_to_turns(clamp(target[sim_idx], lo, hi)),
                velocity=math.nan,
                accel_limit=100.0,
                velocity_limit=1000.0,
                maximum_torque=3.0,
                watchdog_timeout=0.5,
            ))
        await transport.cycle(cmds, request_attitude=False)
        await asyncio.sleep(DT)
    print("Nominal pose reached.")


# --------------------------------------------------------------------------
# Debug print (simulated mode)
# --------------------------------------------------------------------------

def print_debug(
    base_ang_vel,
    proj_gravity,
    vel_command,
    joint_pos_sim,
    joint_vel_sim,
    last_action,
    target_sim,   # NEW
) -> None:
    joint_pos_act = np.array([
        sim_to_actuator(joint_pos_sim[i], JOINT_MOTOR_MAP[i][1])
        for i in range(ACT_DIM)
    ])
    # Velocity: actuator vel = sim vel (knee offset is constant, derivative is zero)
    joint_vel_act = joint_vel_sim.copy()
    
    target_act = np.array([
        sim_to_actuator(target_sim[i], JOINT_MOTOR_MAP[i][1])
        for i in range(ACT_DIM)
    ])
    
    target_act_clipped = np.array([
        clamp(
            target_act[i],
            JOINT_LIMITS_ACTUATOR[i][0],
            JOINT_LIMITS_ACTUATOR[i][1],
        )
        for i in range(ACT_DIM)
    ])

    print("\n" + "=" * 68)
    print(f" vel_command:  vx={vel_command[0]:+.3f}  vy={vel_command[1]:+.3f}  yaw={vel_command[2]:+.3f}")
    print(f"   (+X=left, +Y=back → forward robot motion = negative vy)")
    print(f" base_ang_vel (rad/s): x={base_ang_vel[0]:+.4f}  y={base_ang_vel[1]:+.4f}  z={base_ang_vel[2]:+.4f}")
    print(f" proj_gravity (body):  x={proj_gravity[0]:+.4f}  y={proj_gravity[1]:+.4f}  z={proj_gravity[2]:+.4f}")
    print(f"   (flat+level → expect ~[0.000, 0.000, -1.000])")
    print()
    print(f" {'Joint':<16} "
          f"{'sim_pos°':>9} {'act_pos°':>9} "
          f"{'sim_tgt°':>9} {'act_tgt°':>9} {'act_clp°':>9} "
          f"{'sim_vel°/s':>11} {'act_vel°/s':>11}")

    print(f" {'-'*16} "
          f"{'-'*9} {'-'*9} "
          f"{'-'*9} {'-'*9} {'-'*9} "
          f"{'-'*11} {'-'*11}")

    print(f" {'-'*16} "
          f"{'-'*9} {'-'*9} "
          f"{'-'*9} {'-'*9} "
          f"{'-'*11} {'-'*11}")

    for i in range(ACT_DIM):
        print(f" {JOINT_NAMES[i]:<16}"
              f" {math.degrees(joint_pos_sim[i]):>9.2f}"
              f" {math.degrees(joint_pos_act[i]):>9.2f}"
              f" {math.degrees(target_sim[i]):>9.2f}"
              f" {math.degrees(target_act[i]):>9.2f}"
              f" {math.degrees(target_act_clipped[i]):>9.2f}"
              f" {math.degrees(joint_vel_sim[i]):>11.2f}"
              f" {math.degrees(joint_vel_act[i]):>11.2f}")
    print()
    print(f" last_action: [{', '.join(f'{a:+.3f}' for a in last_action)}]")
    print("=" * 68)


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

async def main():
    simulated = SIMULATED_MODE or not HARDWARE_AVAILABLE

    # ---- Gamepad ----
    pygame.init()
    pygame.joystick.init()
    gamepad = None
    if pygame.joystick.get_count() > 0:
        gamepad = pygame.joystick.Joystick(0)
        gamepad.init()
        print(f"Gamepad: {gamepad.get_name()}")
    else:
        print("WARNING: No gamepad — vel_command will be zero.")

    # ---- Hardware init ----
    transport   = None
    controllers = None
    results     = {}

    if not simulated:
        transport   = create_transport()
        controllers = create_controllers(transport)
        await async_stop_all_motors(controllers, transport)
        await asyncio.sleep(0.2)
    else:
        print("*** SIMULATED MODE — no moteus commands sent ***")

    # ---- Socket ----
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.005)
    mac_addr = (MAC_IP, MAC_PORT)

    # ---- IMU + joints init ----
    last_imu_result      = None
    current_actuator_pos = DEFAULT_JOINT_POS_ACTUATOR.copy()

    if not simulated:
        print("Waiting for initial IMU...")
        while last_imu_result is None:
            last_imu_result = await get_imu_data(transport, last_imu_result)
        print("IMU ready.")

        print("Reading initial joint positions...")
        raw = await transport.cycle(
            [controllers[mid].make_query() for mid, _ in JOINT_MOTOR_MAP],
            request_attitude=False,
        )
        results = {r.id: r for r in raw if r is not None}
        current_joint_pos_sim, _ = parse_moteus_results(results)
        current_actuator_pos = np.array([
            sim_to_actuator(current_joint_pos_sim[i], JOINT_MOTOR_MAP[i][1])
            for i in range(ACT_DIM)
        ])
        await interpolate_to_nominal(controllers, transport, current_actuator_pos)

    # ---- Control loop state ----
    last_action      = np.zeros(ACT_DIM, dtype=np.float32)
    last_targets_sim = DEFAULT_JOINT_POS_SIM.copy()
    vel_command      = np.zeros(3, dtype=np.float32)
    need_reset       = True   # <-- ADD THIS 
    
    step = 0 # Loop counter for logging

    print(f"\nRunning at {CONTROL_LOOP_HZ}Hz | action_scale={ACTION_SCALE} | obs_dim={OBS_DIM}")
    print("Body frame: +X=left  +Y=back  +Z=up")
    print("  forward = negative vy  |  left = positive vx\n")

    next_time = time.monotonic()

    try:
        while True:
            step += 1
            next_time += DT

            # ---- Gamepad ----
            if gamepad is not None:
                pygame.event.pump()
                lx = gamepad.get_axis(0)   # left stick X:  right=+1
                ly = gamepad.get_axis(1)   # left stick Y:  down=+1 (forward=negative)
                rx = gamepad.get_axis(3)   # right stick X: right=+1

                # +X=left:  stick left = lx negative → vel_command[0] negative = right
                # Need to flip: stick left should be positive vx (left)
                vel_command[0] = -lx * VX_MAX   # stick left → +vx (left) ✓

                # +Y=back: stick forward = ly negative → negative vy = forward ✓
                vel_command[1] =  ly * VY_MAX

                # yaw: right stick left = rx negative → positive yaw (CCW) ✓
                vel_command[2] = -rx * YAW_MAX

            # ---- IMU ----
            if not simulated:
                if last_imu_result is None:
                    last_imu_result = await get_imu_data(transport, last_imu_result)
                    if last_imu_result is None:
                        await asyncio.sleep(DT)
                        continue
                euler_rad = last_imu_result.euler_rad
                rates     = last_imu_result.rate_dps
                corrected_euler = apply_imu_rotation_correction(
                    euler_rad.roll, euler_rad.pitch, euler_rad.yaw
                )
                omega_rad_s = apply_imu_rotation_correction_dps_to_rad_s(
                    rates.x, rates.y, rates.z
                )
            else:
                corrected_euler = np.zeros(3)
                omega_rad_s     = np.zeros(3)

            base_ang_vel = np.array(omega_rad_s, dtype=np.float32)
            proj_grav    = projected_gravity_from_corrected_euler(
                corrected_euler[0], corrected_euler[1], corrected_euler[2]
            ).astype(np.float32)

            # ---- Joint states ----
            if not simulated:
                joint_pos_sim, joint_vel_sim = parse_moteus_results(results)
            else:
                joint_pos_sim = DEFAULT_JOINT_POS_SIM.copy()
                joint_vel_sim = np.zeros(ACT_DIM)

            # ---- Observation ----
            obs = build_obs(
                base_ang_vel, proj_grav, vel_command,
                joint_pos_sim, joint_vel_sim, last_action,
            )

            # ---- Inference via UDP ----                                                                                                                              
            reset_byte = bytes([1 if need_reset else 0])                                                                                                             
            sock.sendto(reset_byte + obs.tobytes(), mac_addr)                                                                                                          
            need_reset = False   # only True on very first step
            try:                                                                                                                                                       
                data, _ = sock.recvfrom(ACT_DIM * 4)
                action           = np.frombuffer(data, dtype=np.float32).copy()
                last_action      = action
                last_targets_sim = DEFAULT_JOINT_POS_SIM + action * ACTION_SCALE
            except socket.timeout:
                print("UDP timeout — holding last action")
                action = last_action

            # ---- Actuate ----
            if not simulated:
                cmds = build_moteus_commands(controllers, action)
                last_imu_result = await cycle_commands_and_update_IMU(
                    last_imu_result, cmds, transport
                )
                raw     = await transport.cycle([], request_attitude=False)
                results = {r.id: r for r in (raw or []) if r is not None}
            else:
              if step % LOG_EVERY_N == 0:
                print_debug(
                    base_ang_vel, proj_grav, vel_command,
                    joint_pos_sim, joint_vel_sim, last_action,
                    last_targets_sim,
                )

            # ---- Timing ----
            sleep_time = next_time - time.monotonic()
            if sleep_time > 0:
                await asyncio.sleep(sleep_time)
            else:
                print(f"Loop overrun by {-sleep_time * 1000:.1f}ms")

    except KeyboardInterrupt:
        print("\nStopping...")
        if not simulated:
            await interpolate_to_nominal(controllers, transport, current_actuator_pos)
            await asyncio.sleep(0.5)
    finally:
        if not simulated:
            await transport.cycle(
                [controllers[mid].make_stop() for mid, _ in JOINT_MOTOR_MAP]
            )
        sock.close()
        pygame.quit()
        print("Done.")


if __name__ == "__main__":
    asyncio.run(main())