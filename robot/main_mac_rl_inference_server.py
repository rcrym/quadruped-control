"""
mac_inference_server.py
-----------------------
Runs on the Mac. Receives 45-dim obs from Pi, runs policy, returns 12-dim action.

Usage:
    python mac_inference_server.py --policy path/to/exported/policy.pt

policy.pt exported from IsaacLab via export_policy_as_jit().

Observation layout (45 dims, base_lin_vel removed):
  [0:3]   base_ang_vel
  [3:6]   projected_gravity
  [6:9]   velocity_commands [vx, vy, yaw_rate]
  [9:21]  joint_pos_rel
  [21:33] joint_vel
  [33:45] last_action
"""

import argparse
import socket
import numpy as np
import torch

LISTEN_IP   = "0.0.0.0" # means open to all interfaces
LISTEN_PORT = 5005
OBS_DIM     = 45   # base_lin_vel removed
ACT_DIM     = 12


def load_policy(path: str) -> torch.nn.Module:
    print(f"Loading policy: {path}")
    policy = torch.jit.load(path, map_location="cpu")
    policy.eval()
    print("Policy loaded.")
    return policy


def run_server(policy_path: str):
    policy = load_policy(policy_path)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))
    print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}")
    print(f"Expecting obs_dim={OBS_DIM}, returning act_dim={ACT_DIM}")

    count = 0
    with torch.inference_mode():
        while True:
            try:
                data, addr = sock.recvfrom(OBS_DIM * 4)  # float32 = 4 bytes

                if len(data) != OBS_DIM * 4:
                    print(f"Bad packet: {len(data)} bytes, expected {OBS_DIM * 4}")
                    continue

                obs_np     = np.frombuffer(data, dtype=np.float32).copy()
                obs_tensor = torch.from_numpy(obs_np).unsqueeze(0)  # (1, 45)
                act_tensor = policy(obs_tensor)                      # (1, 12)
                act_np     = act_tensor.squeeze(0).numpy().astype(np.float32)

                sock.sendto(act_np.tobytes(), addr)

                count += 1
                if count % 100 == 0:
                    print(f"[{count}] action min={act_np.min():+.3f} max={act_np.max():+.3f} "
                          f"mean_abs={np.abs(act_np).mean():.3f}")

            except KeyboardInterrupt:
                print("\nShutting down.")
                break
            except Exception as e:
                print(f"Error: {e}")

    sock.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--policy", required=True,
                        help="Path to policy.pt (from export_policy_as_jit)")
    args = parser.parse_args()
    run_server(args.policy)