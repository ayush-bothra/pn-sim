# utils.py
import math
import numpy as np

def norm(v):
    return math.hypot(v[0], v[1])

def unit(v):
    n = norm(v)
    if n == 0:
        return (0.0, 0.0)
    return (v[0]/n, v[1]/n)

def perp(v):
    # rotates (x,y) by +90 degrees
    return (-v[1], v[0])

def dot(a,b):
    return a[0]*b[0] + a[1]*b[1]

def sub(a,b):
    return (a[0]-b[0], a[1]-b[1])

def add(a,b):
    return (a[0]+b[0], a[1]+b[1])

def mul(v, s):
    return (v[0]*s, v[1]*s)

def angle_wrap(a):
    # wrap to [-pi, pi]
    import math
    return (a + math.pi) % (2*math.pi) - math.pi
