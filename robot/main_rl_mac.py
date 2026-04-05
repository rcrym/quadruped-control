"""
mac_inference_server.py
-----------------------
Runs on the Mac.
Listens for observation vectors from the Pi, runs the policy, sends actions back.

Usage:
    python mac_inference_server.py --policy path/to/exported/policy.pt

The policy.pt should be exported from IsaacLab with export_policy_as_jit().
"""

import argparse
import socket
import numpy as np
import torch

# --------------------------------------------------------------------------
# Config
# --------------------------------------------------------------------------
LISTEN_IP   = "0.0.0.0"   # listen on all interfaces
LISTEN_PORT = 5005
OBS_DIM     = 45           # base_lin_vel removed
ACT_DIM     = 12


# --------------------------------------------------------------------------
# Load policy
# --------------------------------------------------------------------------

def load_policy(path: str) -> torch.nn.Module:
    print(f"Loading policy from: {path}")
    policy = torch.jit.load(path, map_location="cpu")
    policy.eval()
    print("Policy loaded.")
    return policy


# --------------------------------------------------------------------------
# Main server loop
# --------------------------------------------------------------------------

def run_server(policy_path: str):
    policy = load_policy(policy_path)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))
    print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}")
    print("Waiting for observations from Pi...")

    packet_count = 0

    with torch.inference_mode():
        while True:
            try:
                data, addr = sock.recvfrom(OBS_DIM * 4)   # float32 = 4 bytes each

                if len(data) != OBS_DIM * 4:
                    print(f"Unexpected packet size: {len(data)} bytes, expected {OBS_DIM * 4}")
                    continue

                # Parse observation
                obs_np = np.frombuffer(data, dtype=np.float32).copy()
                obs_tensor = torch.from_numpy(obs_np).unsqueeze(0)  # (1, 45)

                # Run policy
                action_tensor = policy(obs_tensor)  # (1, 12)
                action_np = action_tensor.squeeze(0).numpy().astype(np.float32)

                # Send action back to Pi
                sock.sendto(action_np.tobytes(), addr)

                packet_count += 1
                if packet_count % 50 == 0:
                    print(f"Packets: {packet_count} | Last action range: [{action_np.min():.3f}, {action_np.max():.3f}]")

            except KeyboardInterrupt:
                print("\nShutting down server.")
                break
            except Exception as e:
                print(f"Error: {e}")
                continue

    sock.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--policy",
        type=str,
        required=True,
        help="Path to exported policy.pt (from export_policy_as_jit)",
    )
    args = parser.parse_args()
    run_server(args.policy)