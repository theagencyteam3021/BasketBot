import rtde_control
import time
import math

rtde_c = rtde_control.RTDEControlInterface("10.30.21.101")

# Cocked: arm "behind" relative to world 0, ready to swing backward in base frame
q_cocked = [
    math.pi,   # J1 fixed at 180°
    0.8,       # J2 more positive
    1.8,       # J3 flexed
    -1.57,
    0.0,
    0.0
]

# Release: arm swung toward local -X (world 0 direction)
q_release = [
    math.pi,
    -0.2,      # J2 more negative
    0.7,       # J3 more extended
    -1.57,
    0.0,
    0.0
]

# Move to cocked pose slowly
rtde_c.moveJ(q_cocked, speed=0.5, acceleration=0.5)

time.sleep(0.2)

# Fast throw motion
#rtde_c.moveJ(q_release, speed=2.0, acceleration=5.0)

# Trigger gripper open at the right moment
# (You will need to time this experimentally)
# Example:
time.sleep(0.18)
open_gripper()

# Follow-through (optional)
