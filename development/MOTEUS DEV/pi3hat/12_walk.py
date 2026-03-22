import time
import math
import moteus
import moteus_pi3hat

## Hardware constants ##
GEAR_RATIO      = 8.0

# Link lengths (mm)
L1 = 79.5
L2 = 120.0
L3 = 120.0

# Motion limits
ACCEL_LIMIT     = 10.0
VEL_LIMIT       = 50.0
MAX_TORQUE      = 5.0

# Control constants
CONTROL_HZ      = 200.0


## Default standing position ##

HOME = (0.0, L1, -240.0 / math.sqrt(2))


## Vector helper functions ##

Vector3 = tuple[float, float, float]

def vadd(a: Vector3, b: Vector3) -> Vector3:
    return (a[0]+b[0], a[1]+b[1], a[2]+b[2])

def vsub(a: Vector3, b: Vector3) -> Vector3:
    return (a[0]-b[0], a[1]-b[1], a[2]-b[2])

def vscale(v: Vector3, s: float) -> Vector3:
    return (v[0]*s, v[1]*s, v[2]*s)

def vlerp(a: Vector3, b: Vector3, alpha: float) -> Vector3:
    return (
        a[0] + alpha*(b[0]-a[0]),
        a[1] + alpha*(b[1]-a[1]),
        a[2] + alpha*(b[2]-a[2]),
    )

def vdot(a: Vector3, b: Vector3) -> float:
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]

def vmadd(p: Vector3, v: Vector3, s: float) -> Vector3:
    return (p[0]+s*v[0], p[1]+s*v[1], p[2]+s*v[2])

def vnorm(v: Vector3) -> float:
    return math.sqrt(vdot(v, v))
  
