"""
throw_planner.py  -  plan and execute a whip throw on a UR3e with a passive scoop.

Replaces throw_solver.py. Built for your UniversalRobot class (ur_robot.py).

THE MOTION
----------
Wrist 2 is held at 0, which makes the wrist-3 axis parallel to the shoulder,
elbow and wrist-1 axes. All four joints then swing in one vertical plane and
their contributions to ball speed add up, like a whip. The throw is a single
joint-linear movej:

    q_start --(accelerate)--> --(cruise)--> q_release --(decelerate)--> q_end

The passive scoop lets go when the arm starts braking, so the ball leaves at
q_release with velocity J(q_release) @ u * omega. Base joint (q1) aims.

WHY NOT WRIST 3 ALONE
---------------------
ur_rtde caps moveJ at 3.14 rad/s. Wrist 3 alone at that speed gives ~1.8 m/s at
the ball. 3.5 m out and 1 m up needs ~6-7 m/s (drag included). Shoulder +
elbow + wrist1 + wrist3 together can reach ~9.9 m/s, so the planner normally
needs only ~70 % of the speed cap.

SAFETY
------
Run plan() offline first, then execute against URSim, then rehearse() on the
real robot WITHOUT the ball at low speed, then throw. Check the printed flange
and elbow speeds against your safety configuration.
"""

from __future__ import annotations

import math
import threading
import time
import pygame
pygame.mixer.init()
from dataclasses import dataclass, field

import numpy as np

G = 9.81
RHO_AIR = 1.2
URRTDE_MAX_JOINT_SPEED = 3.14     # ur_rtde rejects moveJ above this
URRTDE_MAX_JOINT_ACCEL = 40.0



@dataclass
class Rig:
    # Ball centre in the TOOL FLANGE frame [m]. x/y = along the shaft (in the
    # flange plane), z = out of the flange (clamp thickness). Measure from the
    # flange centre to the centre of the ball sitting in the cup.
    ball_in_flange: tuple = (0.56, 0.0, 0.03)
    ball_mass: float = 0.020          # kg
    ball_diameter: float = 0.062      # m
    drag_coeff: float = 0.50          # sphere ~0.47-0.5; calibrate if needed

    # Everything bolted to the flange incl. ball. WEIGH IT.
    payload_mass: float = 0.45        # kg TODO: get real avlue
    payload_cog: tuple = (0.20, 0.0, 0.03)   # m, in flange frame TODO: get real value

    # Joints that swing: (base, shoulder, elbow, wrist1, wrist2, wrist3)
    swing: tuple = (0, 1, 1, 1, 0, 1)

    accel: float = 15.0               # rad/s^2, leading-axis accel and decel
    cruise: float = 0.05              # rad at constant speed before release
    omega_limit: float = 0.80 * URRTDE_MAX_JOINT_SPEED   # keep headroom

    # (q3, q4, q6) at release. None = choose the most extended shape (max lever).
    release_shape: tuple | None = None

    # Nothing (ball, flange, wrists, elbow) may go below this z during the throw.
    # Base frame origin is at the bottom of the base, i.e. the table surface.
    z_min: float = 0.08

    # Acceptable launch elevations TODO: get real values
    elev_min_deg: float = 25.0
    elev_max_deg: float = 70.0

    # Minimum entry angle at the hoop (below horizontal). 0 = take the
    # lowest-speed shot. Raising it makes the hoop effectively bigger but
    # costs swing speed.
    entry_min_deg: float = 0.0

    @property
    def drag_k(self):
        area = math.pi * self.ball_diameter ** 2 / 4
        return 0.5 * RHO_AIR * self.drag_coeff * area / self.ball_mass


@dataclass
class Calibration:
    speed_gain: float = 1.0           # real ball speed / model ball speed
    azimuth_bias: float = 0.0         # rad, added to q1


# =============================================================================
# UR3e kinematics (official DH parameters)
# =============================================================================

_A = (0.0, -0.24355, -0.2132, 0.0, 0.0, 0.0)
_D = (0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921)
_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)


def _dh(i, q):
    ct, st = math.cos(q), math.sin(q)
    ca, sa = math.cos(_ALPHA[i]), math.sin(_ALPHA[i])
    return np.array([
        [ct, -st * ca, st * sa, _A[i] * ct],
        [st, ct * ca, -ct * sa, _A[i] * st],
        [0.0, sa, ca, _D[i]],
        [0.0, 0.0, 0.0, 1.0],
    ])


def points(q, ball_in_flange):
    """Positions of the parts that can hit the table, in base frame."""
    M = np.eye(4)
    origins = []
    for i in range(6):
        origins.append(M[:3, 3].copy())
        M = M @ _dh(i, q[i])
    flange = M[:3, 3]
    ball = M[:3, :3] @ np.asarray(ball_in_flange) + flange
    return {
        "elbow": origins[2],
        "wrist1": origins[3],
        "wrist2": origins[4],
        "wrist3": origins[5],
        "flange": flange,
        "mid_shaft": 0.5 * (flange + ball),
        "ball": ball,
    }


def point_velocity(q, u, name, ball_in_flange, eps=1e-6):
    """d(point)/dt for joint velocity u (finite difference, fine here)."""
    q = np.asarray(q, float)
    p0 = points(q, ball_in_flange)[name]
    p1 = points(q + eps * np.asarray(u, float), ball_in_flange)[name]
    return (p1 - p0) / eps


# =============================================================================
# ballistics with air drag (matters: 20 g / 62 mm ball loses ~6 % speed)
# =============================================================================

def fly(v, theta, dz, k, dt=0.004):
    """Planar flight from the release point.

    Returns (horizontal distance, flight time, entry angle) at the moment the
    ball comes DOWN through height dz relative to release, or None.
    """
    s = np.array([0.0, 0.0, v * math.cos(theta), v * math.sin(theta)])

    def f(s):
        speed = math.hypot(s[2], s[3])
        return np.array([s[2], s[3], -k * speed * s[2], -G - k * speed * s[3]])

    t = 0.0
    while t < 3.0:
        k1 = f(s)
        k2 = f(s + 0.5 * dt * k1)
        k3 = f(s + 0.5 * dt * k2)
        k4 = f(s + dt * k3)
        s_new = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if s_new[3] < 0 and s[1] >= dz > s_new[1]:
            a = (s[1] - dz) / (s[1] - s_new[1])
            x = s[0] + a * (s_new[0] - s[0])
            vx = s[2] + a * (s_new[2] - s[2])
            vy = s[3] + a * (s_new[3] - s[3])
            return x, t + a * dt, math.atan2(-vy, vx)
        s, t = s_new, t + dt
    return None


def speed_for(d, dz, theta, k):
    """Release speed that lands the ball d metres out at height dz."""
    lo, hi = 0.5, 25.0
    if (r := fly(hi, theta, dz, k)) is None or r[0] < d:
        return None
    for _ in range(35):
        mid = 0.5 * (lo + hi)
        r = fly(mid, theta, dz, k)
        if r is None or r[0] < d:
            lo = mid
        else:
            hi = mid
    return hi


# =============================================================================
# planning
# =============================================================================

@dataclass
class ThrowPlan:
    hoop: np.ndarray
    q_start: np.ndarray
    q_release: np.ndarray
    q_end: np.ndarray
    omega: float                  # leading-axis speed for movej [rad/s]
    accel: float                  # leading-axis accel for movej [rad/s^2]
    lever: float                  # ball speed per rad/s of swing [m]
    ball_speed: float             # model release speed incl. calibration [m/s]
    elevation: float              # rad
    entry_angle: float            # rad below horizontal at the hoop
    flight_time: float
    horiz_dist: float
    release_point: np.ndarray
    flange_speed: float
    elbow_speed: float
    cm_per_pct_speed: float       # range change for a 1 % speed error
    swing: np.ndarray = field(repr=False, default=None)

    def summary(self):
        return (
            f"hoop {np.round(self.hoop, 3)}\n"
            f"  release at {np.round(self.release_point, 3)}, "
            f"{self.horiz_dist:.2f} m from hoop\n"
            f"  ball {self.ball_speed:.2f} m/s at {math.degrees(self.elevation):.1f} deg, "
            f"flight {self.flight_time:.2f} s, entry {math.degrees(self.entry_angle):.0f} deg\n"
            f"  movej v={self.omega:.3f} rad/s ({self.omega / URRTDE_MAX_JOINT_SPEED:.0%} of cap), "
            f"a={self.accel:.1f} rad/s^2\n"
            f"  speeds at release: flange {self.flange_speed:.2f} m/s, "
            f"elbow {self.elbow_speed:.2f} m/s  <- compare with safety config\n"
            f"  1 % speed error = {self.cm_per_pct_speed:.1f} cm range error\n"
            f"  q_start   {np.round(self.q_start, 4).tolist()}\n"
            f"  q_release {np.round(self.q_release, 4).tolist()}\n"
            f"  q_end     {np.round(self.q_end, 4).tolist()}"
        )


class Unreachable(Exception):
    pass


def _auto_shape(rig: Rig):
    """Most extended (q3, q4, q6): maximises ball speed per rad/s of swing."""
    u = np.array(rig.swing, float)
    best, best_shape = 0.0, None
    grid = np.linspace(-math.pi, math.pi, 73)
    for q4 in grid:
        for q6 in grid:
            q = [0.0, 0.0, 0.0, q4, 0.0, q6]
            lev = np.linalg.norm(point_velocity(q, u, "ball", rig.ball_in_flange))
            if lev > best:
                best, best_shape = lev, (0.0, q4, q6)
    return best_shape


def _aim(p, v, hoop):
    """Base rotation that puts hoop on the ball's horizontal flight line.

    The throw plane is offset sideways from the base axis (DH offsets plus the
    clamp), so this is not simply atan2(hoop).
    Returns (q1, horizontal distance) or None.
    """
    vh = v[:2] / np.linalg.norm(v[:2])
    ph = p[:2]
    s_p = ph @ vh
    foot = ph - s_p * vh
    e = vh[0] * ph[1] - vh[1] * ph[0]
    rho = math.hypot(hoop[0], hoop[1])
    if rho <= abs(e):
        return None
    s_t = math.sqrt(rho * rho - e * e)
    if s_t <= s_p:
        return None                      # hoop is behind the release point
    on_line = foot + s_t * vh
    q1 = math.atan2(hoop[1], hoop[0]) - math.atan2(on_line[1], on_line[0])
    return (q1 + math.pi) % (2 * math.pi) - math.pi, s_t - s_p


def _rot_z(vec, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * vec[0] - s * vec[1], s * vec[0] + c * vec[1], vec[2]])


def _path_ok(q_a, q_b, rig, n=60):
    for s in np.linspace(0, 1, n):
        q = q_a + s * (q_b - q_a)
        for name, pt in points(q, rig.ball_in_flange).items():
            if pt[2] < rig.z_min:
                return False, f"{name} at z={pt[2]:.3f} m"
    if np.any(np.abs(q_a) > 2 * math.pi) or np.any(np.abs(q_b) > 2 * math.pi):
        return False, "joint limit"
    return True, ""


def plan(hoop_xyz, rig: Rig = None, calib: Calibration = None, verbose=False):
    """Plan a throw at a stationary hoop. Picks the shoulder angle that needs the
    LEAST swing speed: at that launch angle, range is first-order insensitive to
    angle errors, which is the most forgiving shot there is."""
    rig = rig or Rig()
    calib = calib or Calibration()
    hoop = np.asarray(hoop_xyz, float)
    k = rig.drag_k

    shape = rig.release_shape or _auto_shape(rig)
    u = np.array(rig.swing, float)
    best, reasons = None, {}

    for sign in (1.0, -1.0):
        us = sign * u
        for q2 in np.radians(np.arange(-180, 180, 2.0)):
            q = np.array([0.0, q2, shape[0], shape[1], 0.0, shape[2]])
            p = points(q, rig.ball_in_flange)["ball"]
            v_unit = point_velocity(q, us, "ball", rig.ball_in_flange)
            lever = np.linalg.norm(v_unit)
            theta = math.atan2(v_unit[2], np.linalg.norm(v_unit[:2]))
            if not math.radians(rig.elev_min_deg) <= theta <= math.radians(rig.elev_max_deg):
                continue

            aimed = _aim(p, v_unit, hoop)
            if aimed is None:
                reasons["geometry"] = reasons.get("geometry", 0) + 1
                continue
            q1, d = aimed
            dz = hoop[2] - p[2]

            v_need = speed_for(d, dz, theta, k)
            if v_need is None:
                continue
            if rig.entry_min_deg > 0:
                if fly(v_need, theta, dz, k)[2] < math.radians(rig.entry_min_deg):
                    reasons["entry too flat"] = reasons.get("entry too flat", 0) + 1
                    continue
            omega = v_need / (lever * calib.speed_gain)
            if omega > rig.omega_limit:
                reasons["too fast"] = reasons.get("too fast", 0) + 1
                continue
            if best is not None and omega >= best[0]:
                continue

            q_rel = q.copy()
            q_rel[0] = q1 + calib.azimuth_bias
            ramp = omega ** 2 / (2 * rig.accel)
            q_start = q_rel - us * (ramp + rig.cruise)
            q_end = q_rel + us * ramp
            ok, why = _path_ok(q_start, q_end, rig)
            if not ok:
                reasons[why.split(" at")[0]] = reasons.get(why.split(" at")[0], 0) + 1
                continue
            best = (omega, q_start, q_rel, q_end, us, lever, v_need, theta, d, dz)

    if best is None:
        raise Unreachable(f"no feasible throw; rejected candidates: {reasons}")

    omega, q_start, q_rel, q_end, us, lever, v_need, theta, d, dz = best
    _, t_f, entry = fly(v_need, theta, dz, k)
    r_plus = fly(v_need * 1.01, theta, dz, k)[0]
    flange_v = np.linalg.norm(point_velocity(q_rel, us, "flange", rig.ball_in_flange)) * omega
    elbow_v = np.linalg.norm(point_velocity(q_rel, us, "elbow", rig.ball_in_flange)) * omega

    result = ThrowPlan(
        hoop=hoop, q_start=q_start, q_release=q_rel, q_end=q_end,
        omega=omega, accel=rig.accel, lever=lever, ball_speed=v_need,
        elevation=theta, entry_angle=entry, flight_time=t_f, horiz_dist=d,
        release_point=points(q_rel, rig.ball_in_flange)["ball"],
        flange_speed=flange_v, elbow_speed=elbow_v,
        cm_per_pct_speed=100 * (r_plus - d), swing=us,
    )
    if verbose:
        print(result.summary())
    return result


# =============================================================================
# calibration from real throws
# =============================================================================

@dataclass
class Trial:
    plan: ThrowPlan
    observed_xyz: tuple     # where the ball came DOWN through the hoop's height


def calibrate(trials, rig: Rig = None, current: Calibration = None):
    """Fit speed_gain and azimuth_bias. Throw at 4-5 hoop positions, 3-4 throws
    each, mark where the ball crosses hoop height, then fit once."""
    rig = rig or Rig()
    current = current or Calibration()
    gains, biases = [], []
    for tr in trials:
        p = tr.plan
        obs = np.asarray(tr.observed_xyz, float)
        rel = p.release_point[:2]
        line = p.hoop[:2] - rel
        line /= np.linalg.norm(line)
        miss = obs[:2] - rel

        # sideways miss -> base rotation that would have removed it
        lateral = line[0] * miss[1] - line[1] * miss[0]      # + = landed left
        biases.append(-lateral / np.linalg.norm(obs[:2]))

        # distance along the throw line -> speed that would have produced it
        d_obs = float(line @ miss)
        dz_obs = obs[2] - p.release_point[2]
        v_eff = speed_for(d_obs, dz_obs, p.elevation, rig.drag_k)
        if v_eff:
            v_model = p.omega * p.lever        # speed the model thought it made
            gains.append(v_eff / v_model)

    new = Calibration(
        speed_gain=float(np.median(gains)),
        azimuth_bias=current.azimuth_bias + float(np.median(biases)),
    )
    print(f"speed_gain   {new.speed_gain:.3f}  (spread {np.std(gains):.3f}, n={len(gains)})")
    print(f"azimuth_bias {math.degrees(new.azimuth_bias):+.2f} deg "
          f"(spread {math.degrees(np.std(biases)):.2f} deg)")
    return new


# =============================================================================
# execution with your UniversalRobot class
# =============================================================================

class _JointLogger(threading.Thread):
    """Records actual joint speeds during the throw so you can see whether the
    controller really delivered the commanded speed."""

    def __init__(self, rtde_r, period=0.002):
        super().__init__(daemon=True)
        self.r, self.period = rtde_r, period
        self.samples, self._stop_event = [], threading.Event()

    def run(self):
        t0 = time.perf_counter()
        while not self._stop_event.is_set():
            self.samples.append((time.perf_counter() - t0,
                                 list(self.r.getActualQ()),
                                 list(self.r.getActualQd())))
            time.sleep(self.period)

    def stop(self):
        self._stop_event.set()
        self.join()


def _preflight(robot, rig):
    robot.set_target_payload(rig.payload_mass, list(rig.payload_cog))
    for getter in ("getSpeedScaling", "getTargetSpeedFraction"):
        fn = getattr(robot.rtde_r, getter, None)
        if fn is not None and fn() < 0.999:
            raise RuntimeError(
                f"{getter}() = {fn():.2f}. Set the teach-pendant speed slider to 100 %; "
                f"otherwise every throw is silently slowed down.")


def rehearse(robot, p: ThrowPlan, rig: Rig, safe_q, fraction=0.15):
    """Run the exact throw path slowly. NO BALL in the scoop."""
    _preflight(robot, rig)
    robot.movej(list(safe_q), a=1.0, v=0.5)
    robot.movej(list(p.q_start), a=1.0, v=0.5)
    input("Rehearsal (no ball). Area clear? Enter to continue...")
    robot.movej(list(p.q_end), a=p.accel * fraction ** 2, v=p.omega * fraction)
    #robot.movej(list(safe_q), a=1.0, v=0.5)


def throw(robot, p: ThrowPlan, rig: Rig, safe_q, confirm=True):
    """Execute a planned throw. Returns the joint log."""
    sound = pygame.mixer.Sound("alarm.mp3")
    sound.play()
    assert p.omega <= URRTDE_MAX_JOINT_SPEED and p.accel <= URRTDE_MAX_JOINT_ACCEL
    _preflight(robot, rig)

    robot.movej(list(safe_q), a=1.0, v=0.5)
    robot.movej(list(p.q_start), a=1.0, v=0.5)
    if confirm:
        input("Ball loaded, area clear? Enter to THROW...")

    log = _JointLogger(robot.rtde_r)
    log.start()
    robot.movej(list(p.q_end), a=p.accel, v=p.omega)   # blocking
    log.stop()

    time.sleep(0.3)
    robot.movej(list(safe_q), a=1.0, v=0.5)

    # did we actually get the speed we asked for?
    swing_joints = np.flatnonzero(p.swing)
    peak = max(np.max(np.abs(np.array(qd)[swing_joints])) for _, _, qd in log.samples)
    ratio = peak / p.omega
    print(f"peak swing speed {peak:.3f} rad/s = {ratio:.1%} of commanded")
    if ratio < 0.97:
        print("WARNING: controller slowed the throw (safety limits / speed scaling). "
              "Calibration will absorb this only if it happens identically every time.")
    return log.samples


# =============================================================================

if __name__ == "__main__":
    rig = Rig()
    print(f"drag constant k = {rig.drag_k:.4f} 1/m\n")
    p = plan((0, -3.5, 1.0), rig, verbose=True)

    # Usage on the robot:
    print("starting...")
    from modules.URrobotRTDE import UniversalRobot
    print("moving home")
    SAFE_Q = [1.57,-0.53,-1.06,-1.61,-0.05,-3.1
    ]  # a pose near the windup, reachable without hitting anything
    with UniversalRobot("10.30.21.100") as robot:
         #rehearse(robot, p, rig, SAFE_Q)    # first, without ball
         inputStr = ""
         while inputStr.lower() != "q":
            log = throw(robot, p, rig, SAFE_Q)
            print("returning home...")
            inputStr = input("Fire Again? Enter 'Q' to quit")

