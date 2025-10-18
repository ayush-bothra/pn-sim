# entities.py
import math
from utils import unit, perp, norm, dot, sub, add, mul

class Target:
    def __init__(self, pos, vel):
        self.pos = pos
        self.vel = vel
        self.trail = []

    def update(self, dt):
        self.pos = add(self.pos, mul(self.vel, dt))
        self.trail.append(self.pos)
        if len(self.trail) > 500:
            self.trail.pop(0)

class Missile:
    def __init__(self, pos, vel, speed):
        self.pos = pos
        self.vel = vel  # initial velocity vector (magnitude = speed)
        self.speed = speed
        self.trail = []

    def apply_normal_accel(self, a_n, dt):
        # a_n is scalar normal acceleration magnitude (positive => rotate velocity to left)
        t = unit(self.vel)
        n = perp(t)  # left normal
        a_vec = (n[0]*a_n, n[1]*a_n)
        # integrate velocity (semi-implicit)
        self.vel = (self.vel[0] + a_vec[0]*dt, self.vel[1] + a_vec[1]*dt)
        # re-normalize to speed (maintain approx constant speed)
        vn = norm(self.vel)
        if vn > 1e-6:
            self.vel = (self.vel[0] * (self.speed / vn), self.vel[1] * (self.speed / vn))

    def update(self, dt):
        self.pos = (self.pos[0] + self.vel[0]*dt, self.pos[1] + self.vel[1]*dt)
        self.trail.append(self.pos)
        if len(self.trail) > 1000:
            self.trail.pop(0)

def compute_guidance(missile, target, N):
    # relative vectors
    rx = target.pos[0] - missile.pos[0]
    ry = target.pos[1] - missile.pos[1]
    rvx = target.vel[0] - missile.vel[0]
    rvy = target.vel[1] - missile.vel[1]
    r2 = rx*rx + ry*ry
    r = math.sqrt(r2) if r2>0 else 1e-9

    # LOS angular rate (exact)
    lambda_dot = (rx * rvy - ry * rvx) / (r2 if r2>1e-9 else 1e-9)

    # closing speed
    Vc = - (rx * rvx + ry * rvy) / r

    # PN normal acceleration magnitude
    a_n = N * Vc * lambda_dot

    return a_n, lambda_dot, Vc, r
