import numpy as np
from numpy.typing import NDArray


def print_foot_positions(foot_positions: dict[str, NDArray[np.float64]]) -> None:
    print("┌─────────────────────────────────────────┐")
    print("│           Foot Positions (m)            │")
    print("├──────┬──────────────┬──────────────┬────┤")
    print("│  Leg │      X       │      Y       │  Z │")
    print("├──────┼──────────────┼──────────────┼────┤")
    for name, pos in foot_positions.items():
        print(f"│  {name:<3} │  {pos[0]:+.4f}    │  {pos[1]:+.4f}    │ {pos[2]:+.3f} │")
    print("└──────┴──────────────┴──────────────┴────┘")
