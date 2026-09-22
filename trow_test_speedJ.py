import time
from ur_rtde import rtde_control

rtde_c = rtde_control.RTDEControlInterface("192.168.0.10")

# 1) Go to cocked pose (same as before, adjust to your setup)
q_cocked = [0.0, -1.22, 1.92, -1.57, 0.0, 0.0]
rtde_c.moveJ(q_cocked, speed=0.5, acceleration=0.5)
time.sleep(0.2)

# 2) Throw parameters
T_total = 0.25      # total throw duration [s]
dt = 0.002          # control period [s] ~ 500 Hz
release_time = 0.18 # when to open gripper [s]

v2_max = 1.5        # rad/s
v3_max = 2.0        # rad/s
j3_delay = 0.03     # s

def j2_vel(t):
    # simple trapezoid: 0-0.05 ramp up, 0.05-0.15 hold, 0.15-0.25 ramp down
    if t < 0.0 or t > T_total:
        return 0.0
    if t < 0.05:
        return v2_max * (t / 0.05)
    elif t < 0.15:
        return v2_max
    else:
        return v2_max * max(0.0, (T_total - t) / 0.10)

def j3_vel(t):
    # same shape, delayed
    td = t - j3_delay
    if td < 0.0:
        return 0.0
    if td < 0.05:
        return v3_max * (td / 0.05)
    elif td < 0.15:
        return v3_max
    elif td < 0.25:
        return v3_max * max(0.0, (0.25 - td) / 0.10)
    else:
        return 0.0

# 3) Real-time speedJ loop
start = time.time()
released = False

while True:
    t = time.time() - start
    if t > T_total:
        break

    v2 = j2_vel(t)
    v3 = j3_vel(t)

    qd = [0.0, v2, v3, 0.0, 0.0, 0.0]  # joint velocities
    a = 10.0                           # joint acceleration limit
    rtde_c.speedJ(qd, a, dt)

    if (not released) and t >= release_time:
        # 4) Open gripper at release time
        open_gripper()  # <-- your gripper command here
        released = True

    time.sleep(dt)

# 5) Stop motion
rtde_c.speedStop(1.0)  # decelerate over 1 s
