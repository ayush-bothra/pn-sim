# entities.py
import math
from utils import unit, perp, norm, dot, sub, add, mul

EPS = 1e-9

class Target:
    def __init__(self, pos, vel):
        # ensure floats for safety
        self.pos = (float(pos[0]), float(pos[1]))
        self.vel = (float(vel[0]), float(vel[1]))
        self.trail = []

    def update(self, dt):
        # pos and vel are tuples; add returns tuple
        self.pos = add(self.pos, mul(self.vel, dt))
        self.trail.append(self.pos)
        if len(self.trail) > 500:
            self.trail.pop(0)


class Missile:
    def __init__(self, pos, vel, speed, max_lateral_accel=None):
        # pos, vel tuples in meters / m/s
        self.pos = (float(pos[0]), float(pos[1]))
        self.vel = (float(vel[0]), float(vel[1]))
        self.speed = float(speed)
        self.trail = []
        # optional lateral accel limit (m/s^2)
        self.max_lateral_accel = max_lateral_accel

    def apply_normal_accel(self, a_n, dt):
        """
        a_n : scalar normal acceleration (magnitude) positive = left normal
        dt  : timestep
        Applies perpendicular acceleration to velocity, then renormalizes speed.
        Optionally clamps a_n to self.max_lateral_accel.
        """
        # optional saturation
        if self.max_lateral_accel is not None:
            if abs(a_n) > self.max_lateral_accel:
                a_n = math.copysign(self.max_lateral_accel, a_n)

        t = unit(self.vel)     # unit tangent (safe even if vel==0)
        n = perp(t)            # left normal
        a_vec = (n[0]*a_n, n[1]*a_n)

        # semi-implicit integration for velocity
        self.vel = (self.vel[0] + a_vec[0]*dt, self.vel[1] + a_vec[1]*dt)

        # re-normalize to maintain approx constant speed
        vn = norm(self.vel)
        if vn > 1e-12:
            scale = self.speed / vn
            self.vel = (self.vel[0] * scale, self.vel[1] * scale)
        else:
            # If velocity collapsed to zero numerically, restore a small forward speed
            self.vel = (self.speed, 0.0)

    def update(self, dt):
        self.pos = (self.pos[0] + self.vel[0]*dt, self.pos[1] + self.vel[1]*dt)
        self.trail.append(self.pos)
        if len(self.trail) > 1000:
            self.trail.pop(0)


def compute_guidance(missile, target, N):
    """
    Compute PN guidance command for missile -> target.
    Returns: (a_n, lambda_dot, Vc, r)
      a_n        : commanded normal accel (m/s^2)
      lambda_dot : LOS angular rate (rad/s)
      Vc         : closing speed (m/s) - positive when closing
      r          : range (m)
    """
    # relative vectors (target - missile)
    rx = target.pos[0] - missile.pos[0]
    ry = target.pos[1] - missile.pos[1]
    rvx = target.vel[0] - missile.vel[0]
    rvy = target.vel[1] - missile.vel[1]

    # range and squared range
    r = math.hypot(rx, ry)
    r2 = r*r

    # LOS angular rate (exact formula). Use r2+EPS to avoid divide by zero.
    lambda_dot = (rx * rvy - ry * rvx) / (r2 + EPS)

    # closing speed; guard division by zero using max
    Vc = - (rx * rvx + ry * rvy) / max(r, EPS)

    # PN normal acceleration magnitude
    a_n = N * Vc * lambda_dot

    return a_n, lambda_dot, Vc, r
