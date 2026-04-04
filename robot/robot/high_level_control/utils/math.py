import math
from robot.constants import GEAR_RATIO
from scipy.spatial.transform import Rotation

# Math Utilities
def clamp(value: float, lo: float, hi: float) -> float:
    lo, hi = min(lo, hi), max(lo, hi)
    return max(lo, min(value, hi))

def radians_to_turns(rad: float) -> float:
    return rad * (GEAR_RATIO / (2 * math.pi))

def turns_to_deg(turns):
    return turns * (360.0 / GEAR_RATIO)

def quaternion_to_euler(w: float, x, y, z): 
  r = Rotation.from_quat([x, y, z, w], scalar_first=True)
  euler = r.as_euler('xyz',  degrees=True)  # or degrees=False for radians
  return euler

def lerp(a, b, t):
    return a + max(0.0, min(t, 1.0)) * (b - a)