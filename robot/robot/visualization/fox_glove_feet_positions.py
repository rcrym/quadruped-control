import foxglove
from foxglove.schemas import FrameTransform, Timestamp, Quaternion, Vector3
import time
import numpy as np
from numpy.typing import NDArray

def publish_feet_positions(feet_positions: dict[str, NDArray[np.float64]]):

    now = time.time_ns()

    ts = Timestamp(
        sec=now // 1_000_000_000,
        nsec=now % 1_000_000_000,
    )
    
    for foot in feet_positions.items():

      leg_name = foot[0]
      foot_x, foot_y, foot_z = foot[1]

      transform = FrameTransform(
          timestamp=ts,
          parent_frame_id="base_link",
          child_frame_id="leg_link_" + leg_name,
          rotation=Quaternion(
              x=0.0,
              y=0.0,
              z=0.0,
              w=0.0
              # z=math.sin(position_rad / 2.0),
              # w=math.cos(position_rad / 2.0),
          ),
          translation=Vector3(x=foot_x, y=foot_y, z=foot_z),
      )

      foxglove.log("/tf", transform)