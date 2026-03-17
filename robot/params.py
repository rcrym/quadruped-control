# Actuator parameters
ACCEL_LIMIT = 10.0 # [turns/s^2]
VEL_LIMIT = 50.0 # [turns/s]
MAX_TORQUE = 0.5 # [Nm]
WATCHDOG_TIMEOUT = 0.5 # [s] time after which the motor will stop if no new command is received

# Software parameters
CONTROL_LOOP_HZ = 100 # [Hz]