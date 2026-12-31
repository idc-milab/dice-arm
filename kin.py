"""Geometry of the ROBOTIS OpenMANIPULATOR-X (numbers from ROBOTIS' own robot model).

Frame: origin on the joint-1 axis, at the height of the arm's base. x forward, y left, z up. Metres, radians.
pitch = angle of the gripper below horizontal (pi/2 = pointing straight down).
"""
import math
Z2 = 0.017 + 0.0595            # joint 2 above the base
UP = (0.024, 0.128)            # joint 2 -> joint 3 (forward, up) at zero pose
LA, AL = math.hypot(*UP), math.atan2(*UP)
LB = 0.124                     # joint 3 -> joint 4
LT = 0.147                     # joint 4 -> end of the bare fingers (ROBOTIS mesh; 156 with the white covers, taken off 31.12)
TIP_UP = math.radians(13)      # the fingertips sit this much above the gripper's own axis; from the side photo with the measured joint angles, fits try 1
TIP_HALF = 0.013               # half the fingertip's height across the gripper, for the lowest corner when tilted
LIMITS = [(-math.pi, math.pi), (-1.87, 1.5), (-1.5, 1.4), (-1.7, 1.97)]


def fk(q):
    q1, q2, q3, q4 = q
    a, b, p = q2 + AL, q2 + q3, q2 + q3 + q4
    r = LA * math.sin(a) + LB * math.cos(b) + LT * math.cos(p - TIP_UP)
    z = Z2 + LA * math.cos(a) - LB * math.sin(b) - LT * math.sin(p - TIP_UP)
    return r * math.cos(q1), r * math.sin(q1), z, p


def lowest(q):
    """Height of the lowest corner of the fingertips."""
    _, _, z, p = fk(q)
    return z - TIP_HALF * abs(math.cos(p))


PLATE = (-0.065, 0.109)        # the round black plate the arm stands on: centre behind joint 1 (design file), radius (measured)


def safe(q, table_z):
    """False if the fingertips would be in the table, or low enough to hit the round plate."""
    x, y, z, _ = fk(q)
    if lowest(q) < table_z + .002: return False
    return z > .035 or math.hypot(x - PLATE[0], y) > PLATE[1] + .045


def ik(x, y, z, pitch=math.pi / 2):
    """Joint angles that put the fingertips at x,y,z. Raises ValueError if out of reach."""
    r, q1 = math.hypot(x, y), math.atan2(y, x)
    wr, wz = r - LT * math.cos(pitch - TIP_UP), z + LT * math.sin(pitch - TIP_UP) - Z2
    d = math.hypot(wr, wz)
    if not abs(LA - LB) < d < LA + LB:
        raise ValueError(f"out of reach: r={r:.3f} z={z:.3f}")
    lift = math.atan2(wz, wr)
    a = math.acos((LA**2 + d**2 - LB**2) / (2 * LA * d))      # elbow up
    q2 = math.pi / 2 - (lift + a) - AL
    ex, ez = LA * math.sin(q2 + AL), LA * math.cos(q2 + AL)
    b = math.atan2(-(wz - ez), wr - ex)
    q = [q1, q2, b - q2, pitch - b]
    for i, (v, (lo, hi)) in enumerate(zip(q, LIMITS)):
        if not lo <= v <= hi:
            raise ValueError(f"joint {i+1} past its limit: {v:.2f}")
    return q


def ik_any(x, y, z, pitches=(90, 80, 70, 60)):
    """Steepest gripper angle that reaches the point."""
    err = None
    for p in pitches:
        try:
            return ik(x, y, z, math.radians(p))
        except ValueError as e:
            err = e
    raise err
